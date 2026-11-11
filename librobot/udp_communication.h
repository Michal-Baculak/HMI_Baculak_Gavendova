#ifndef UDP_COMMUNICATION_H
#define UDP_COMMUNICATION_H

#ifdef _WIN32
#define NOMINMAX
#include<windows.h>

#else
#include <termios.h>
#include <unistd.h>
#include "unistd.h"
#include<arpa/inet.h>
#include<unistd.h>
#include<sys/socket.h>
#endif
#include <string>
#include <vector>
class udp_communication
{
public:
    udp_communication();
    ~udp_communication(){
        // Release the port so a new connection can bind it again.
#ifdef _WIN32
        if(las_s!=-1)
            closesocket(las_s);
        WSACleanup();
#else
        if(las_s!=-1)
            close(las_s);
#endif
    }

    void init_connection(std::string addres,int inport,int outport);
    int sendMessage(const std::vector<unsigned char> &mess);
    int getMessage(char *message, int maxSize);
private:
    struct sockaddr_in las_si_me, las_si_other,las_si_posli;

    int las_s=-1,  las_recv_len;
    int ip_portOut;
    int ip_portIn;
#ifdef _WIN32

        int las_slen;

#else
         unsigned int las_slen;
#endif
};

#endif // UDP_COMMUNICATION_H
