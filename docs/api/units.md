# Units API
RaidZeroLib uses [Au](https://aurora-opensource.github.io/au/) for compile-time dimensional analysis.
The single-header release is vendored at `include/RaidZeroLib/ThirdParty/au/au.hpp` (Apache-2.0).

```cpp
const rz::Point p{au::inches(24.0), au::inches(12.0)};
const double meters = p.X().in(au::meters);
```
