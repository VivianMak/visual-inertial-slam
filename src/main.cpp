#include <exception>
#include <iostream>

#include "slam/slam.hpp"
#include "imu/imu.hpp"


int main(){
    // dont need arguments for now

    try{
        SLAM slam;
        slam.run();
    } catch (const std::exception& e) {
        std::cout << "Caught error: " << e.what() << '\n';
        return 1;
    } 

    std::cout << "Finished executing visual-interial SLAM.\n";

    return 0;

}