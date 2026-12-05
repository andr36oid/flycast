#pragma once

#include <cstring>
#include <string_view>
#include "types.h"

namespace config {

inline constexpr bool isDeadOrAlive2(std::string_view gameId)
{
	return gameId == "RDC-0140" || gameId == "T3601N"
			|| gameId == "T8116D  50" || gameId == "T3602M";
}

inline bool resolveDeferRenderDoneWait(std::string_view gameId, const std::string& policy)
{
	const char *value = policy.c_str();
	if (policy == "-1" || stricmp("auto", value) == 0)
		return isDeadOrAlive2(gameId);
	// Accept the spellings used by the previous boolean option.
	return policy == "1" || stricmp("yes", value) == 0
			|| stricmp("true", value) == 0 || stricmp("on", value) == 0;
}

} // namespace config
