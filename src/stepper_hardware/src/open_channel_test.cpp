#include <chrono>
#include <cmath>
#include <iostream>
#include <thread>

#include "stepper_hardware/stepper_channel.hpp"

using namespace stepper_hardware;
using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;

int main()
{
  try {
    //params aanmaken 
    PhidgetParams params;

    //channel aanmaken
    StepperChannel ch{params};
    std::cout << "Kanaal geopend.\n";

    ch.configure(params);
    const double target = 5.0;
    ch.setTargetPosition(target);

    const auto deadline = Clock::now() + 15s;
    int stable = 0;

    while (Clock::now() < deadline) {
      const double pos = ch.position();
      const bool moving = ch.isMoving();

      const bool done = !moving && std::abs(pos - target) <= params.rescale;
      stable = done ? stable + 1 : 0;
      
      //3 checks zoals practicum 
      if (stable >= 3) {
        std::cout << "Doel bereikt: " << pos << "\n";
        return 0;
      }
      std::this_thread::sleep_for(20ms);
    }
    throw std::runtime_error("Beweging niet tijdig afgerond");

  } catch (const std::exception & e) {
    std::cerr << "Fout: " << e.what() << "\n";
    return 1;
  }
}