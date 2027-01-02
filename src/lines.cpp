#include "physics.hpp"

#include "host.hpp"

#include <algorithm>

namespace physics {

namespace {

/**
 * What a message about an object takes of a connection, and for how many seconds of what that carries messages
 * may wait. `LeastWaiting` of them always may.
 */
constexpr float MessageBits = 280.0f;
constexpr float LongestWait = 0.025f;
constexpr float LeastWaiting = 8.0f;
constexpr float LeastMoves = 1.0f;

/**
 * How much of that is left free by what may wait.
 */
constexpr float FreeShare = 0.5f;

/**
 * How much of what the server lets a player acknowledge in a second they are sent before moves wait, whoever sent
 * it, and how many seconds of that at once.
 */
constexpr float AcksShare = 0.7f;
constexpr float AcksBurst = 0.1f;

/**
 * How much of what a player may acknowledge in a second may be on its way to them. A connection that stopped for a
 * moment brings the answers to all of it at once, on top of those of the second that follows.
 */
constexpr float AwayShare = 0.15f;

void measure(int playerid, Line& line) {
	host::Queue queue = host::queueOf(playerid);
	float most = AcksShare * queue.acks;
	// What was really sent counts, by anyone and every time, and no more than it takes a second to make up for
	float sent = float(queue.asked - line.asked) + float(std::max(queue.resends - line.resends, 0));
	line.acks = std::clamp(line.acks + line.taken - sent + most * float(state().now - line.at), -most, most * AcksBurst);
	line.taken = 0.0f;
	line.asked = queue.asked;
	line.away = AwayShare * queue.acks - float(queue.away + queue.waiting);
	line.full = std::max(queue.bits * LongestWait / MessageBits, LeastWaiting);
	line.room = line.full - float(queue.waiting);
	if (queue.resends != line.resends) {
		line.resends = queue.resends;
		line.resentAt = state().now;
	}
	line.at = state().now;
	line.moves = std::max(queue.bits / MessageBits, LeastMoves) / 2.0f;
}

}

float movesFor(int playerid) {
	takeRoom(playerid, 0);
	return state().playerLines[size_t(playerid)].moves;
}

bool resentSince(int playerid, double time) {
	takeRoom(playerid, 0);
	return state().playerLines[size_t(playerid)].resentAt > time;
}

bool takeRoom(int playerid, int messages, Rank rank, bool fleeting) {
	std::vector<Line>& lines = state().playerLines;
	if (playerid >= int(lines.size())) {
		lines.resize(size_t(playerid) + 1);
	}
	Line& line = lines[size_t(playerid)];
	if (line.at != state().now) {
		measure(playerid, line);
	}
	float kept = rank == Rank::First ? 0.0f : rank == Rank::Usual ? keptShare() : std::max(keptShare(), FreeShare);
	if (line.room < float(messages) + kept * line.full || (!fleeting && std::min(line.acks, line.away) < float(messages))) {
		return false;
	}
	line.room -= float(messages);
	if (!fleeting) {
		line.acks -= float(messages);
		line.away -= float(messages);
		line.taken += float(messages);
	}
	return true;
}

}
