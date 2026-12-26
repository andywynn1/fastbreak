// Remembers which tracker ID is which player, as set by the user.
#pragma once

#include "core/types.hpp"

#include <map>
#include <vector>

namespace fb {

class Roster {
public:
    static constexpr int kMaxPlayers = 10;

    // This ID is player 1 to 10. If the player had another ID, that one loses the number, so
    // giving a lost player their number again is all it takes to fix them. 0 clears the ID.
    void assign(int id, int player);

    // Fills in Track::player.
    void apply(std::vector<Track>& tracks) const;

private:
    std::map<int, int> playerOf_;  // ID -> player
};

// ID of the visible person at a point in the picture, 0 if there is none. Where boxes overlap
// it takes the one whose feet are lowest, who is in front.
int idAtPoint(const std::vector<Track>& tracks, cv::Point2f p);

}  // namespace fb
