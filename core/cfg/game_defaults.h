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
