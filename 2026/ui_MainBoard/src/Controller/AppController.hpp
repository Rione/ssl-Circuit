#pragma once

#include "Model/RobotState.hpp"
#include "touchscreen.h"
#include "Media/MediaExecutor.hpp"

class AppController {
public:
  AppController(TOUCHSCREEN* touch, MediaExecutor* media)
      : touch(touch), media(media) {}

  void init();
  void updateInput(RobotState& state);
  void updateTimers(RobotState& state);
  void processSerial(RobotState& state);

private:
  TOUCHSCREEN* touch;
  MediaExecutor* media;
  bool wasTouched = false;

  void handleSidebarTouch(int touchX, int touchY, RobotState& state);
  void handleTestAreaTouch(int touchX, int touchY, RobotState& state);
  void sendStmSerial(RobotState& state);
};
