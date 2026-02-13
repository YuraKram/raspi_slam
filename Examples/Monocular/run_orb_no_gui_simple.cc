#include <iostream>
#include <chrono>
#include <opencv2/opencv.hpp>
#include <System.h>

int main(int argc, char **argv) {
    if (argc != 3) {
        std::cerr << "Usage: " << argv[0] << " <vocabulary> <settings>" << std::endl;
        return 1;
    }

    // FALSE в конце = БЕЗ GUI
    ORB_SLAM3::System SLAM(argv[1], argv[2], ORB_SLAM3::System::MONOCULAR, false);
    
    cv::VideoCapture cap(0);
    if (!cap.isOpened()) {
        std::cerr << "ERROR: Cannot open camera!" << std::endl;
        return 1;
    }
    
    cap.set(cv::CAP_PROP_FRAME_WIDTH, 2592);
    cap.set(cv::CAP_PROP_FRAME_HEIGHT, 1944);
    
    std::cout << "ORB-SLAM3 started (no GUI). Press Ctrl+C to stop." << std::endl;
    std::cout << "Camera: 2592x1944" << std::endl;
    
    int frame_count = 0;
    cv::Mat frame;
    
    while (true) {
        if (!cap.read(frame) || frame.empty()) {
            std::cerr << "Failed to grab frame" << std::endl;
            break;
        }
        
        double timestamp = std::chrono::duration_cast<std::chrono::duration<double>>(
            std::chrono::steady_clock::now().time_since_epoch()).count();
        
        // Основная функция SLAM
        SLAM.TrackMonocular(frame, timestamp);
        
        frame_count++;
        if (frame_count % 30 == 0) {
            std::cout << "Frames processed: " << frame_count << std::endl;
        }
    }
    
    std::cout << "Shutting down..." << std::endl;
    SLAM.Shutdown();
    SLAM.SaveTrajectoryTUM("trajectory.txt");
    std::cout << "Trajectory saved to trajectory.txt" << std::endl;
    
    return 0;
}
