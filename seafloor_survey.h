/*
 * STUDENT CODE - OPTIONAL - EDIT, REPLACE, OR DELETE
 */

#pragma once

#include <vector>

#include "mothership.h"

class SeafloorSurvey
{
public:
  void setRobotCount(int count);
  void recordDebris(Location location);
  int getSignalStrength(Location location) const;
  
private:
  int robotCount = 0;
  std::vector<std::vector<int>> debrisLocations; // TOY APPROACH
};
