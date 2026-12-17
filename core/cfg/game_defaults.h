#pragma once

#include <cstring>
#include <string>
#include <string_view>
#include "types.h"

namespace config {

inline constexpr bool isDeadOrAlive2(std::string_view gameId)
{
	return gameId == "RDC-0140" || gameId == "T3601N"
			|| gameId == "T8116D  50" || gameId == "T3602M";
}

// SH4 FR0-FR15 kept in host registers across blocks (rec_arm64.cpp usePinnedFr): on where it measured faster
// (0.6 to 3.6 % less translated code, exact); the 13 other test games lost with it, so unknown games stay off.
inline bool defaultPinFr(std::string_view id)
{
	return isDeadOrAlive2(id)
			|| id == "HDR-0165" || id == "HDR-0159"     // Sonic Adventure 2, Crazy Taxi 2
			|| id == "T1401N" || id == "T1401M"         // Soul Calibur
			|| id == "T1219N"                           // Project Justice
			|| id == "T-9701N" || id == "T1208N"        // Mortal Kombat Gold, Tech Romancer
			|| id == "T38706M" || id == "T1222N"        // Ikaruga, GigaWing 2
			|| id == "MK-51012"                         // Metropolis Street Racer
			|| id == "Dolphin Blue" || id == "MAMO NORO" || id == "BLOPON";
}

inline bool resolveGameToggle(const std::string& policy, bool gameDefault)
{
	const char *value = policy.c_str();
	if (policy == "-1" || stricmp("auto", value) == 0)
		return gameDefault;
	return policy == "1" || stricmp("yes", value) == 0
			|| stricmp("true", value) == 0 || stricmp("on", value) == 0;
}

inline bool resolveDeferRenderDoneWait(std::string_view gameId, const std::string& policy)
{
	return resolveGameToggle(policy, isDeadOrAlive2(gameId) || gameId == "T36802N");
}

inline constexpr bool defaultMaliHwDepth(std::string_view gameId)
{
	return gameId == "MK-5113650"
			|| gameId == "T36802N"
			|| gameId == "T1212N";
}

} // namespace config
