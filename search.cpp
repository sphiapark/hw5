
/*
 * STUDENT CODE - EDIT THIS FILE
 */

#include "search.h"

#include <algorithm>
#include <vector>
#include <limits>

Search::Search(Mothership &mothership)
    : mothership(mothership)
{
}

SearchResult Search::findShipwreck()
{
    const int n = mothership.getRobotCount();

    if (n == 0)
    {
        return SearchResult{false, Location{}};
    }

    // Store each robot's position and safe travel limit.
    std::vector<int> positions(n);
    std::vector<int> limits(n, TETHER_LENGTH);

    for (int robot = 0; robot < n; ++robot)
    {
        positions[robot] = mothership.getRobotPosition(robot);
    }

    // Find the closest abyss along each robot's path.
    for (const Location &abyss : mothership.getAbysses())
    {
        limits[abyss.robot] = std::min(
            limits[abyss.robot], abyss.segment - 1);
    }

    // Use a simpler approach for very large robot counts
    // to reduce runtime and memory costs.
    if (n > 1000)
    {
        for (int robot = 0; robot < n; ++robot)
        {
            if (positions[robot] >= limits[robot])
                continue;

            if (mothership.getActiveRobot() != robot)
                mothership.switchToRobot(robot);

            while (positions[robot] < limits[robot])
            {
                int distance = std::min(
                    MAX_SEGMENTS_PER_DRIVE,
                    limits[robot] - positions[robot]);

                DriveResult result =
                    mothership.driveActiveRobot(distance);

                positions[robot] += result.segmentsMoved;

                if (result.reason ==
                    DriveStopReason::ShipwreckFound)
                {
                    return SearchResult{
                        true, Location{robot, positions[robot]}};
                }
            }
        }

        return SearchResult{false, Location{}};
    }

    // Each robot has a sorted vector of discovered debris.
    std::vector<std::vector<int>> debris(n);

    // Count debris within the signal range of a position.
    auto countDebris = [&](int robot, int position)
    {
        const std::vector<int> &locations = debris[robot];

        auto first = std::lower_bound(
            locations.begin(),
            locations.end(),
            position - SIGNAL_RANGE);

        auto last = std::upper_bound(
            locations.begin(),
            locations.end(),
            position + SIGNAL_RANGE);

        return static_cast<int>(last - first);
    };

    // Calculate signal strength using the robot's own
    // path and the paths of its immediate neighbors.
    auto signalStrength = [&](int robot)
    {
        int position = positions[robot];
        int left = (robot + n - 1) % n;
        int right = (robot + 1) % n;

        int signal = countDebris(robot, position);

        if (left != robot)
            signal += countDebris(left, position);

        if (right != robot && right != left)
            signal += countDebris(right, position);

        return signal;
    };

    const int BATCH_SIZE = 1000;
    const int SIGNAL_WEIGHT = 2000;
    const int MAX_SIGNAL_BONUS = 100000;

    while (true)
    {
        int selectedRobot = -1;
        long long bestPriority =
            std::numeric_limits<long long>::max();

        // Select the most promising unfinished robot.
        for (int robot = 0; robot < n; ++robot)
        {
            if (positions[robot] >= limits[robot])
                continue;

            int signal = signalStrength(robot);

            long long bonus = std::min(
                static_cast<long long>(MAX_SIGNAL_BONUS),
                static_cast<long long>(signal) * SIGNAL_WEIGHT);

            // Prefer unexplored paths and strong debris signals.
            long long priority =
                static_cast<long long>(positions[robot]) - bonus;

            // Slightly favor the active robot to avoid switching.
            if (robot == mothership.getActiveRobot())
                priority -= SWITCH_COST;

            if (priority < bestPriority)
            {
                bestPriority = priority;
                selectedRobot = robot;
            }
        }

        // All reachable paths have been exhausted.
        if (selectedRobot == -1)
        {
            return SearchResult{false, Location{}};
        }

        if (mothership.getActiveRobot() != selectedRobot)
        {
            mothership.switchToRobot(selectedRobot);
        }

        // Drive a batch of segments before selecting again.
        int batchEnd = std::min(
            limits[selectedRobot],
            positions[selectedRobot] + BATCH_SIZE);

        while (positions[selectedRobot] < batchEnd)
        {
            int distance = std::min(
                MAX_SEGMENTS_PER_DRIVE,
                batchEnd - positions[selectedRobot]);

            DriveResult result =
                mothership.driveActiveRobot(distance);

            positions[selectedRobot] += result.segmentsMoved;

            if (result.reason == DriveStopReason::ShipwreckFound)
            {
                return SearchResult{
                    true,
                    Location{
                        selectedRobot,
                        positions[selectedRobot]}};
            }

            if (result.reason == DriveStopReason::DebrisFound)
            {
                debris[selectedRobot].push_back(
                    positions[selectedRobot]);
            }
        }
    }
}
