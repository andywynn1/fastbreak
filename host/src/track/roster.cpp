#include "track/roster.hpp"

namespace fb {

void Roster::assign(int id, int player) {
    if (id <= 0 || player < 0 || player > kMaxPlayers) return;
    playerOf_.erase(id);
    if (player == 0) return;
    for (auto it = playerOf_.begin(); it != playerOf_.end();) {
        it = it->second == player ? playerOf_.erase(it) : std::next(it);
    }
    playerOf_[id] = player;
}

void Roster::apply(std::vector<Track>& tracks) const {
    for (Track& t : tracks) {
        const auto it = playerOf_.find(t.id);
        t.player = it == playerOf_.end() ? 0 : it->second;
    }
}

int idAtPoint(const std::vector<Track>& tracks, cv::Point2f p) {
    int id = 0;
    float lowest = -1.f;
    for (const Track& t : tracks) {
        if (t.id < 0 || t.missed > 0 || !t.box.contains(p)) continue;
        const float feet = t.box.y + t.box.height;
        if (feet > lowest) {
            lowest = feet;
            id = t.id;
        }
    }
    return id;
}

}  // namespace fb
