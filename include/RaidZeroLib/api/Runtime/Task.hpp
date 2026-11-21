#pragma once

// corral is vendored third-party code: silence warnings that originate inside it.
#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wunused-parameter"
#pragma GCC diagnostic ignored "-Wdangling-pointer"
#endif
#include "RaidZeroLib/ThirdParty/corral/corral.h"
#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC diagnostic pop
#endif

namespace rz {

/// @brief A coroutine. Lazy: nothing runs until it is co_awaited (directly or via anyOf/allOf).
template <class T = void>
using Task = corral::Task<T>;

using corral::allOf;
using corral::anyOf;
using corral::noncancellable;

}  // namespace rz
