#include <iostream>
#include <algorithm>
#include <fstream>
#include <chrono>
#include <unistd.h>

#include <opencv2/opencv.hpp>
#include <System.h>

using namespace std;

int main(int argc, char **argv)
{
    if(argc != 3)
    {
        cerr << endl << "Usage: ./raspi_mono path_to_vocabulary path_to_settings" << endl;
        cerr << "Example: ./raspi_mono Vocabulary/ORBvoc.txt raspberry_camera.yaml" << endl;
        return 1;
    }

    cout << endl << "==========================================" << endl;
    cout << "ORB-SLAM3 Raspberry Pi Camera (2592x1944)" << endl;
    cout << "==========================================" << endl << endl;
    
    ORB_SLAM3::System SLAM(argv[1], argv[2], ORB_SLAM3::System::MONOCULAR, false);
    
    cout << "Initializing Raspberry Pi Camera..." << endl;
    
    cv::VideoCapture cap(0, cv::CAP_V4L2);
    
    if (!cap.isOpened()) {
        cerr << "ERROR: Cannot open camera!" << endl;
        return -1;
    }
    
    // Устанавливаем высокое разрешение из калибровки
    cap.set(cv::CAP_PROP_FRAME_WIDTH, 2592);
    cap.set(cv::CAP_PROP_FRAME_HEIGHT, 1944);
    cap.set(cv::CAP_PROP_FPS, 13.6);
    
    // Проверяем установленные параметры
    double width = cap.get(cv::CAP_PROP_FRAME_WIDTH);
    double height = cap.get(cv::CAP_PROP_FRAME_HEIGHT);
    double fps = cap.get(cv::CAP_PROP_FPS);
    
    cout << "Camera: " << width << "x" << height << " @" << fps << "fps" << endl;
    cout << "Press 'q' to quit, 's' to save trajectory" << endl;
    cout << "==========================================" << endl;
    
    cv::Mat frame;
    double tframe;
    int frame_count = 0;
    
    while(true)
    {
        if (!cap.read(frame) || frame.empty()) {
            cerr << "ERROR: Failed to grab frame" << endl;
            break;
        }
        
        tframe = chrono::duration_cast<chrono::duration<double>>(
            chrono::steady_clock::now().time_since_epoch()).count();
        
        SLAM.TrackMonocular(frame, tframe);
        
        cv::imshow("RPi Camera - ORB-SLAM3", frame);
        
        char key = (char)cv::waitKey(1);
        if (key == 'q' || key == 27) {
            break;
        }
        else if (key == 's') {
            SLAM.SaveTrajectoryTUM("trajectory.txt");
            cout << "Trajectory saved" << endl;
        }
        
        frame_count++;
        if (frame_count % 50 == 0) {
            cout << "Frames: " << frame_count << endl;
        }
    }
    
    cout << "Shutting down..." << endl;
    SLAM.Shutdown();
    SLAM.SaveTrajectoryTUM("final_trajectory.txt");
    
    cap.release();
    cv::destroyAllWindows();
    
    return 0;
}