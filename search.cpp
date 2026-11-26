/*
 * STUDENT CODE - EDIT THIS FILE
 */

#include "search.h"

#include <algorithm>
#include <queue>
#include <vector>

using namespace std;

// Store info about robot
struct RobotPriority
{
  int robot;
  int signal;
  int pos;
  int version;
};

// Which robot has the highest priority?
struct CompareRobotPriority
{
  bool operator()(const RobotPriority& a, const RobotPriority& b) const
  {
    // Higher signal strength means higher priority
    if (a.signal != b.signal)
    {
      return a.signal < b.signal;
    }

    // If signals are eqaul, use the less distance-traveled robot
    if (a.pos != b.pos)
    {
      return a.pos > b.pos;
    }

    return a.robot > b.robot;
  }
};

Search::Search(Mothership &mothership)
    : mothership(mothership)
{
}

SearchResult Search::findShipwreck()
{
  /* TOY APPROACH - Depth First Search - (CHANGE OR REPLACE) */
  int numRobots = mothership.getRobotCount();
  const std::vector<Location> &abysses = mothership.getAbysses();

  // Store max distance of robot
  vector<int> maxDistance(numRobots, TETHER_LENGTH);

  // Find closest abyss
  for (int i=0; i < static_cast<int>(abysses.size()); ++i)
  {
    int robot = abysses[i].robot;
    if (robot >= 0 && robot < numRobots)
    {
      int currPos = mothership.getRobotPosition(robot);
      if(abysses[i].segment > currPos)
      {
        maxDistance[robot] = min(maxDistance[robot], abysses[i].segment - 1);
      }
    }
  }
  vector<bool> finished(numRobots, false);
  vector<int> versions(numRobots, 0);

  // Create priority queue
  priority_queue<RobotPriority, vector<RobotPriority>, 
  CompareRobotPriority> robotQueue;

  // Add all robots to robotQueue
  for (int robot = 0; robot < numRobots; ++robot)
  {
    int pos = mothership.getRobotPosition(robot);
    if(pos >= maxDistance[robot])
    {
      finished[robot] = true;
    }
    else
    {
      RobotPriority priority;
      priority.robot = robot;
      priority.pos = pos;
      priority.signal = seafloorSurvey.getSignalStrength(Location{robot, pos});
      priority.version = versions[robot];
      robotQueue.push(priority);
    }
  }
  // Search until shipwreck is found or priority queue is empty
  while (!robotQueue.empty())
  {
    RobotPriority curr = robotQueue.top();
    robotQueue.pop();
    int robot = curr.robot;

    if (curr.version == versions[robot] && !finished[robot])
    {
      int pos = mothership.getRobotPosition(robot);

      if (pos < maxDistance[robot])
      {
        // Switch robots when needed
        if (mothership.getActiveRobot() != robot)
        {
          mothership.switchToRobot(robot);
        }

        int safeDistance = maxDistance[robot] - pos;
        int driveDistance = min(MAX_SEGMENTS_PER_DRIVE, safeDistance);
        DriveResult result = mothership.driveActiveRobot(driveDistance);

        if(result.reason == DriveStopReason::ShipwreckFound)
        {
          return SearchResult{
            true, Location{robot, mothership.getRobotPosition(robot)
            }
          };
        }
        bool foundDebris = result.reason == DriveStopReason::DebrisFound;

        // Keep track of newly found debris
        if (foundDebris)
        {
          Location debrisLocation{
            robot, mothership.getRobotPosition(robot)
          };
          seafloorSurvey.recordDebris(debrisLocation);
        }
        int newPosition = mothership.getRobotPosition(robot);

        if (newPosition == pos || newPosition >= maxDistance[robot])
        {
          finished[robot] = true;
          ++versions[robot];
        }
        else
        {
          // Update priority queue when debris is located
          if (foundDebris)
          {
            int firstRobot = max(0, robot - 1);
            int lastRobot = min(numRobots - 1, robot + 1);

            for (int r = firstRobot; r <= lastRobot; ++r)
            {
              if(!finished[r])
              {
                ++versions[r];
                int rPosition = mothership.getRobotPosition(r);
                RobotPriority updated;

                updated.robot = r;
                updated.pos = rPosition;
                updated.signal = seafloorSurvey.getSignalStrength(
                  Location{r, rPosition});
                updated.version = versions[r];
                robotQueue.push(updated);
              }
            }
          }
          else
          {
            // Update the robot if no debris found.
            ++versions[robot];
            RobotPriority updated;
            updated.robot = robot;
            updated.pos = newPosition;
            updated.signal = seafloorSurvey.getSignalStrength(
              Location{robot, newPosition});
            updated.version = versions[robot];

            robotQueue.push(updated);
          }
        }
      }
      else
      {
        finished[robot] = true;
      }
    }
  }
  
  // No shipwreck was found within reach
  return SearchResult{false, Location{}};
}
