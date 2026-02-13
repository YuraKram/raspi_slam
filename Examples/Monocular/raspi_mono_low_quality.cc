#include <iostream>
#include <chrono>
#include <opencv2/opencv.hpp>
#include <System.h>

using namespace std;

int main(int argc, char **argv)
{
    if (argc != 3)
    {
        cerr << "Usage: " << argv[0] << " path_to_vocabulary path_to_settings" << endl;
        return -1;
    }

    // Create SLAM system (MONOCULAR)
    ORB_SLAM3::System SLAM(
        argv[1],
        argv[2],
        ORB_SLAM3::System::MONOCULAR,
        true
    );

    // Open Raspberry Pi camera via V4L2
    cv::VideoCapture cap(0, cv::CAP_V4L2);

    if (!cap.isOpened())
    {
        cerr << "ERROR: Cannot open camera" << endl;
        return -1;
    }

    cap.set(cv::CAP_PROP_FRAME_WIDTH, 640);
    cap.set(cv::CAP_PROP_FRAME_HEIGHT, 480);
    cap.set(cv::CAP_PROP_FPS, 15);

    cout << "Camera opened successfully." << endl;

    cv::Mat frame, gray;

    while (true)
    {
        cap >> frame;

        if (frame.empty())
        {
            cerr << "Empty frame!" << endl;
            continue;
        }

        // Convert to grayscale (ORB-SLAM3 требует CV_8UC1)
        cv::cvtColor(frame, gray, cv::COLOR_BGR2GRAY);

        double timestamp = std::chrono::duration_cast<std::chrono::duration<double>>(
            std::chrono::steady_clock::now().time_since_epoch()).count();

        SLAM.TrackMonocular(gray, timestamp);

        cv::imshow("Frame", frame);

        if (cv::waitKey(1) == 27) // ESC
            break;
    }

    SLAM.Shutdown();

    return 0;
}
