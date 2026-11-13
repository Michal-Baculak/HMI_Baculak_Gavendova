Notes on running the DemoRMR:
- Robot connections takes too much space. I would like it Smaller, and visually more alarming, when disconnected, so that it is clear that connection needs to be established. After connecting, it can be just a small portion of the screen
- The camera view needs to 
- Separate the top bar from the rest of the windows, for example by border.
- move the save, load, clear return to dock and mission control controls to the top panel. 
- Leave the manual control arrows where they are only in a "development mode". Add a macro or something to hide them during the "production". 

- We need an indication of mission success during and after completion - mission was successful if a ball was located. Indicate a successful mission with confetti if possible, and a failed mission with the dark souls you died screen but the text should say "You Failed" instead of "You Died"
- In the recordings window, move the play, rewind and speed controls to the center
- remove events, and make the position info status more readable (split into rows). Also, in the real run, we wont have info about the true position, just the AMCL
- the docking will be guided with 3 IR sensors, we will test that on the real robot only. 

- make the color of the inflated walls match the color mode
- make the lidar points green no matter the color mode
- remove redundant information in brackets, for example, (hold to drive) or (blinking triangle)
- make the dock (after pushing the set dock button) removable
- remove the "then dock" button and keep the return to dock button only
- make sure that after detection the ball will be shown on map as a full red circle
- instead of the camera button, make the button a switch to toggle between camera and map view, meaning that the camera view will be shown instead of the map view and the map view will be shown instead of the camera view. Remove the redundant small lidar view completely
- make the buttons on sides more slim, the camera window too so the main window can be bigger
- remove the scale in the lower left corner
- in the operation point, make sure the robot does a full turn and somewhere in the scripts there should be a sound effect. If you find it, play it as he turns, if not dont bother. Also make a pop up of the provided picture as he turns in the middle of the map, covering half the size of the map. 