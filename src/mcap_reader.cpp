#define MCAP_IMPLEMENTATION
#include <mcap/reader.hpp>
#include <opencv2/opencv.hpp>
#include <iostream>
void printIMU(const std::string& filename)
{
    mcap::McapReader reader;

    const auto status = reader.open(filename);

    if (!status.ok()) {
        std::cerr << "Failed to open IMU file\n";
        return;
    }

    for (const auto& view : reader.readMessages()) {
        std::cout << "Topic: "
                  << view.channel->topic << '\n';

        std::cout << "Timestamp: "
                  << view.message.logTime << '\n';

        std::cout << "Encoding: "
                  << view.channel->messageEncoding << '\n';

        if (view.schema) {
            std::cout << "Schema: "
                      << view.schema->name << '\n';
        }

        std::cout << "Data size: "
                  << view.message.dataSize << " bytes\n";

        std::cout << "--------------------\n";
    }

    reader.close();
}

int main()
{
    cv::VideoCapture camA("/home/amahesh/visual-inertial-slam/data/recording_20261116_112700/recording_2026-11-16_11-27-23/CameraCAM_A.avi");
    cv::VideoCapture camB("/home/amahesh/visual-inertial-slam/data/recording_20261116_112700/recording_2026-11-16_11-27-23/CameraCAM_B.avi");
    cv::VideoCapture camC("/home/amahesh/visual-inertial-slam/data/recording_20261116_112700/recording_2026-11-16_11-27-23/CameraCAM_C.avi");
    printIMU("/home/amahesh/visual-inertial-slam/data/recording_20261116_112700/recording_2026-11-16_11-27-23/IMU.mcap");
    if (!camA.isOpened() ||
        !camB.isOpened() ||
        !camC.isOpened()) {
        std::cerr << "Failed to open camera files\n";
        return 1;
    }

    cv::Mat frameA, frameB, frameC;

    while (true) {
        if (!camA.read(frameA) ||
            !camB.read(frameB) ||
            !camC.read(frameC)) {
            break;
        }

        //cv::imshow("Camera A", frameA);
        cv::imshow("Camera B", frameB);
        // cv::imshow("Camera C", frameC);

        if ((cv::waitKey(33) & 0xff) == 27)
            break;
    }

    return 0;
}
