/*
 * STUDENT CODE - OPTIONAL - EDIT, REPLACE, OR DELETE
 */

#include "seafloor_survey.h"
#include <algorithm>
#include <vector>

void SeafloorSurvey::setRobotCount(int count)
{
  robotCount = count;
  debrisLocations.resize(count);
}
void SeafloorSurvey::recordDebris(Location location)
{
  if (location.robot >= 0){

    // Check for robot's storage
    if (location.robot >= static_cast<int>(debrisLocations.size()))
    {
      debrisLocations.resize(location.robot + 1);
    }
    std::vector<int>& robotDebris = debrisLocations[location.robot];

    // Make sure the same debris isn't accounted for again.
    if (robotDebris.empty() || robotDebris.back() != location.segment)
    {
      // Finding debris occur in increasing order
      if (robotDebris.empty() || robotDebris.back() < location.segment)
      {
      robotDebris.push_back(location.segment);
      } 
      else 
      {
        std::vector<int>::iterator it = std::lower_bound(robotDebris.begin(), 
        robotDebris.end(), location.segment);
        if (it == robotDebris.end() || *it != location.segment)
        {
          robotDebris.insert(it, location.segment);
        }
      }
    }
  }
}

int SeafloorSurvey::getSignalStrength(Location location) const
{
  int signal = 0;
  // Check the robot and its adjacent neighbors
  int firstRobot = (location.robot - 1 + robotCount) % robotCount;
  int middleRobot = location.robot;
  int lastRobot = (location.robot + 1) % robotCount;

  // Calculate segment range
  int minSegment = std::max(0, location.segment - SIGNAL_RANGE);
  int maxSegment = location.segment + SIGNAL_RANGE;

  int robots[3] = {firstRobot, middleRobot, lastRobot};

  for (int i = 0; i < 3; ++i)
  {
    // Find debris segments in range
    int robot = robots[i];
    const std::vector<int>& debris = debrisLocations[robot];
    std::vector<int>::const_iterator first = std::lower_bound(debris.begin(), debris.end(), minSegment);
    std::vector<int>::const_iterator last = std::upper_bound(debris.begin(), debris.end(), maxSegment);
    signal += static_cast<int>(last - first);
  }
  return signal;
}
