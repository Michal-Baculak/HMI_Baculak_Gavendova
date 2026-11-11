#include "librobot.h"




std::function<int(TKobukiData)> libRobot::do_nothing_robot=[](TKobukiData data){std::cout<<"data z kobuki "<<std::endl; return 0;};
std::function<int(LaserMeasurement)> libRobot::do_nothing_laser=[](LaserMeasurement data){std::cout<<"data z rplidar "<<std::endl; return 0;};

libRobot::~libRobot()
{

    ready_promise.set_value();
    if(robotthreadHandle.joinable())
        robotthreadHandle.join();
    if(laserthreadHandle.joinable())
        laserthreadHandle.join();
#ifndef DISABLE_AMCL
    if(amclthreadHandle.joinable())
        amclthreadHandle.join();
#endif
#ifndef DISABLE_OPENCV
    if(camerathreadhandle.joinable())
        camerathreadhandle.join();
#endif
#ifndef DISABLE_SKELETON
    if(skeletonthreadHandle.joinable())
        skeletonthreadHandle.join();
#endif

}

libRobot::libRobot(std::string ipaddressLaser,int laserportRobot, int laserportMe,std::function<int(LaserMeasurement)> &lascallback,std::string ipaddressRobot,int robotportRobot, int robotportMe,std::function<int(TKobukiData)> &robcallback): wasLaserSet(0),wasRobotSet(0),wasCameraSet(0),wasSkeletonSet(0)
{

    setLaserParameters(ipaddressLaser,laserportRobot,laserportMe,lascallback);
    setRobotParameters(ipaddressRobot,robotportRobot,robotportMe,robcallback);
    readyFuture=ready_promise.get_future();

}

///tato funkcia vas nemusi zaujimat
/// toto je funkcia s nekonecnou sluckou,ktora cita data z robota (UDP komunikacia)
void libRobot::robotprocess()
{
    robotCom.init_connection(robot_ipaddress.data(),robot_ip_portIn,robot_ip_portOut);

    std::vector<unsigned char> mess=robot.setDefaultPID();
    robotCom.sendMessage(mess);
#ifdef _WIN32
    Sleep(100);
#else
    usleep(100*1000);
#endif
    mess=robot.setSound(440,1000);
    robotCom.sendMessage(mess);
    unsigned char buff[50000];
    while(1)
    {

        if(readyFuture.wait_for(std::chrono::seconds(0))==std::future_status::ready)
            break;
        memset(buff,0,50000*sizeof(char));
        int retlen=robotCom.getMessage((char*)&buff,sizeof(char)*50000);
        if(retlen<=0)   // timeout or socket error: nothing to parse (an empty buffer would pass the checksum)
            continue;
        //https://i.pinimg.com/236x/1b/91/34/1b9134e6a5d2ea2e5447651686f60520--lol-funny-funny-shit.jpg
        //tu mame data..zavolame si funkciu

        //     memcpy(&sens,buff,sizeof(sens));
        struct timespec t;
        //      clock_gettime(CLOCK_REALTIME,&t);

        int returnval=robot.fillData(sens,(unsigned char*)buff);
        //   std::cout<<"timestamp robot "<<sens.synctimestamp<<" "<<sens.EncoderLeft<<std::endl;
        if(returnval==0)
        {
            //     memcpy(&sens,buff,sizeof(sens));

            std::chrono::steady_clock::time_point timestampf=std::chrono::steady_clock::now();


            ///---toto je callback funkcia...
            std::async(std::launch::async, [this](TKobukiData sensdata) {
            //---tu sa vola amcl najprv
#ifndef DISABLE_AMCL
            calculateAMCL( sens,dist,theta);
#endif
    //-------------------------
                robot_callback(sensdata); },sens);

        }


    }

    std::cout<<"koniec thread2"<<std::endl;
}


void libRobot::setTranslationSpeed(int mmpersec)
{
    std::vector<unsigned char> mess=robot.setTranslationSpeed(mmpersec);
    robotCom.sendMessage(mess);
}

void libRobot::setRotationSpeed(double radpersec) //left
{

    std::vector<unsigned char> mess=robot.setRotationSpeed(radpersec);
    robotCom.sendMessage(mess);
}

void libRobot::setArcSpeed(int mmpersec,int radius)
{
    std::vector<unsigned char> mess=robot.setArcSpeed(mmpersec,radius);
    robotCom.sendMessage(mess);
}
void libRobot::setSound(int noteinHz,int durationMs)
{
    std::vector<unsigned char> mess=robot.setSound(noteinHz,durationMs);
    robotCom.sendMessage(mess);
}

#ifndef DISABLE_AMCL
void libRobot::calculateAMCL(TKobukiData sens,float &ddist, float &dtheta)
{
    std::lock_guard<std::mutex> lock(amclMutex);
    if(!hasPrevEncoders)
    {
        prevEncLeft=sens.EncoderLeft;
        prevEncRight=sens.EncoderRight;
        hasPrevEncoders=true;
    }
    short leftadd=sens.EncoderLeft-prevEncLeft;
    short rightadd=sens.EncoderRight-prevEncRight;

    double ddistAddition=((double)(leftadd+rightadd)/2.0)*tickToMeter; //--toto su metre
    ddist+=1000.0*ddistAddition;

    double thetaAddition= ((double)(rightadd-leftadd)/b)*tickToMeter;
    dtheta+=thetaAddition;
    prevEncLeft=sens.EncoderLeft;
    prevEncRight=sens.EncoderRight;
}
#endif
///tato funkcia vas nemusi zaujimat
/// toto je funkcia s nekonecnou sluckou,ktora cita data z lidaru (UDP komunikacia)
void libRobot::laserprocess()
{

    laserCom.init_connection(laser_ipaddress.data(),laser_ip_portIn,laser_ip_portOut);


    std::vector<unsigned char> command={0x00};
    //najskor posleme prazdny prikaz
    //preco?
    //https://ih0.redbubble.net/image.74126234.5567/raf,750x1000,075,t,heather_grey_lightweight_raglan_sweatshirt.u3.jpg
    laserCom.sendMessage(command);

    LaserMeasurement measure;
    int recvlen;
    while(1)
    {

        if(readyFuture.wait_for(std::chrono::seconds(0))==std::future_status::ready)
            break;
        if((recvlen=laserCom.getMessage((char *)&measure.Data,sizeof(LaserData)*1000))==-1)
            continue;

        //    std::cout<<"dostal tolkoto "<<recvlen<<std::endl;
        measure.numberOfScans=recvlen/sizeof(LaserData);
        //tu mame data..zavolame si funkciu-- vami definovany callback

        std::async(std::launch::async, [this](LaserMeasurement sensdata) { laser_callback(sensdata); },measure);
        ///ako som vravel,toto vas nemusi zaujimat
#ifndef DISABLE_AMCL
        if(wasAMCLSet==1)   // AMCL bezi len ak sa uspesne nacitala mapa
        {
            // AMCL runs in its own thread on the newest scan, so a slow AMCL step
            // never delays the lidar data (obstacle detection depends on it)
            std::lock_guard<std::mutex> lock(scanMutex);
            latestScan=measure;
            hasLatestScan=true;
            scanReady.notify_one();
        }
#endif

    }
    std::cout<<"koniec thread"<<std::endl;
}

#ifndef DISABLE_AMCL
void libRobot::amclprocess()
{
    LaserMeasurement scan;
    while(readyFuture.wait_for(std::chrono::seconds(0))!=std::future_status::ready)
    {
        {
            std::unique_lock<std::mutex> lock(scanMutex);
            if(!scanReady.wait_for(lock,std::chrono::milliseconds(100),[this]{return hasLatestScan;}))
                continue;
            scan=latestScan;
            hasLatestScan=false;
        }
        // particles are used only by this thread; the lock covers just the hand-over
        float stepDist,stepTheta,seedMm,seedRad;
        bool reseed;
        Particle seed;
        {
            std::lock_guard<std::mutex> lock(amclMutex);
            stepDist=dist;
            stepTheta=theta;
            dist=0;
            theta=0;
            reseed=hasPendingPose;
            hasPendingPose=false;
            seed=pendingPose;
            seedMm=pendingSpreadMm;
            seedRad=pendingSpreadRad;
        }
        if(reseed)
        {
            std::normal_distribution<float> n(0.0f,1.0f);
            for(Particle &p:particles)
            {
                p.x=seed.x+seedMm*n(amcld.rng);
                p.y=seed.y+seedMm*n(amcld.rng);
                p.theta=seed.theta+seedRad*n(amcld.rng);
                p.weight=1.0f;
            }
        }
        amcld.amclStep(particles,scan,amclmap,stepDist,stepTheta);
        Particle best=amcld.getBestParticle(particles);
        bestparticle=best;
        if(amcl_callback!=nullptr)
            amcl_callback(best.x,best.y,best.theta);
    }
}
#endif


void libRobot::robotStart()
{
    if(wasRobotSet==1)
    {
        std::function<void(void)> f =std::bind(&libRobot::robotprocess,this);
        robotthreadHandle=std::move(std::thread(f));
    }
    if(wasLaserSet==1)
    {
        std::function<void(void)> f2 =std::bind(&libRobot::laserprocess, this);
        laserthreadHandle=std::move(std::thread(f2));
    }
#ifndef DISABLE_AMCL
    if(wasLaserSet==1 && wasAMCLSet==1)
        amclthreadHandle=std::thread(&libRobot::amclprocess,this);
#endif
#ifndef DISABLE_OPENCV
    if(wasCameraSet==1)
    {
        std::function<void(void)> f3 =std::bind(&libRobot::imageViewer, this);
        camerathreadhandle=std::move(std::thread(f3));
    }
#endif
#ifndef DISABLE_SKELETON
    if(wasSkeletonSet==1)
    {
        std::function<void(void)> f4=std::bind(&libRobot::skeletonprocess, this);
        skeletonthreadHandle=std::move(std::thread(f4));
    }
#endif

}

#ifndef DISABLE_OPENCV
void libRobot::imageViewer()
{
    // bounded timeouts: an unreachable camera must not block disconnecting for ~30 s
    const std::vector<int> streamParams={cv::CAP_PROP_OPEN_TIMEOUT_MSEC,2000,cv::CAP_PROP_READ_TIMEOUT_MSEC,2000};
    cv::VideoCapture cap;
    cap.open(camera_link,cv::CAP_FFMPEG,streamParams);
    cv::Mat frameBuf;
    while(1)
    {

        if(readyFuture.wait_for(std::chrono::seconds(0))==std::future_status::ready)
            break;
        cap >> frameBuf;
        if(frameBuf.empty())
        {
            // stream not available (yet): do not spin, try again shortly
            std::this_thread::sleep_for(std::chrono::milliseconds(200));
            if(!cap.isOpened())
                cap.open(camera_link,cv::CAP_FFMPEG,streamParams);
            continue;
        }


        // tu sa vola callback..
        std::async(std::launch::async, [this](cv::Mat camdata) { camera_callback(camdata.clone()); },frameBuf);
#ifdef _WIN32
        cv::waitKey(1);
#else
        usleep(1*1000);
#endif

    }
    cap.release();
}
#endif

#ifndef DISABLE_SKELETON
void libRobot::skeletonprocess()
{

    skeletonCom.init_connection(skeleton_ipaddress,skeleton_ip_portIn,skeleton_ip_portOut);

    char command=0x00;

    skeleton bbbk;
    double measure[225];
    while(1)
    {
        if(readyFuture.wait_for(std::chrono::seconds(0))==std::future_status::ready)
            break;
        if(skeletonCom.getMessage((char *)&bbbk.joints,sizeof(char)*1800)==-1)
            continue;



        std::async(std::launch::async, [this](skeleton skele) { skeleton_callback(skele); },bbbk);
    }
    std::cout<<"koniec thread"<<std::endl;
}

#endif
