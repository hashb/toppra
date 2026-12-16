#include <cmath>
#include <stdexcept>
#include <toppra/parametrizer.hpp>
#include <toppra/toppra.hpp>

namespace toppra {

Parametrizer::Parametrizer(GeometricPathPtr path, const Vector& gridpoints,
                           const Vector& vsquared)
    : m_path(path), m_gridpoints(gridpoints) {
  if (!path || gridpoints.size() < 2 || gridpoints.size() != vsquared.size())
    throw std::invalid_argument(
        "Expected a path and at least two matching gridpoints and squared speeds.");
  if (!gridpoints.allFinite() || !vsquared.allFinite() || (vsquared.array() < 0).any())
    throw std::invalid_argument(
        "Gridpoints and squared speeds must be finite, with nonnegative speeds.");
  for (Eigen::Index i = 1; i < gridpoints.size(); ++i)
    if (gridpoints[i] <= gridpoints[i - 1])
      throw std::invalid_argument("Gridpoints must be strictly increasing.");

  const Bound interval = path->pathInterval();
  if (std::abs(interval[0] - gridpoints[0]) >= TOPPRA_NEARLY_ZERO ||
      std::abs(interval[1] - gridpoints[gridpoints.size() - 1]) >= TOPPRA_NEARLY_ZERO)
    throw std::invalid_argument("Gridpoints must span the path interval.");

  m_configSize = path->configSize();
  m_dof = path->dof();
  m_vs = vsquared.cwiseSqrt();
}

Vector Parametrizer::eval_single(value_type val, int order) const {
  Vector v{1};
  v << val;
  auto results = eval(v, order);
  return results[0];
}

Vectors Parametrizer::eval(const Vector& positions, int order) const {
  if (order < 0 || order > 2)
    throw std::invalid_argument("Expected derivative order 0, 1 or 2.");
  return eval_impl(positions, order);
}

Bound Parametrizer::pathInterval() const { return pathInterval_impl(); }

bool Parametrizer::validate() const { return validate_impl(); }
}  // namespace toppra
