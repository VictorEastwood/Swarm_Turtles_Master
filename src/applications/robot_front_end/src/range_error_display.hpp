#pragma once

#include <QColor>
#include <algorithm>
#include <cmath>

namespace range_display
{
constexpr double kFullScale = 0.20;
constexpr double kMinimumReferenceM = 0.001;

inline bool relative_error(double measured, double reference, double & error)
{
  if (!std::isfinite(measured) || !std::isfinite(reference) ||
    measured <= 0.0 || reference <= kMinimumReferenceM) {return false;}
  error = (measured - reference) / reference;
  return std::isfinite(error);
}

inline QColor error_color(double error)
{
  if (!std::isfinite(error)) {return {};}
  const double fraction = std::clamp(error / kFullScale, -1.0, 1.0);
  // Negative: green -> cyan -> blue -> violet; positive: green -> yellow -> red.
  const double hue = fraction < 0.0 ? 120.0 - fraction * 150.0 : 120.0 - fraction * 120.0;
  return QColor::fromHsvF(hue / 360.0, 0.90, 0.85);
}
}  // namespace range_display
