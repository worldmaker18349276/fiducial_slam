#include "fiducial_slam/transform_with_covariance.hpp"

/*
 * Takes 2 covariances and gives the kalman gain figure
 * Kalmain gain represents how much to trust the new measurement compared to the existing one
 * Taken from equation 12 https://www.bzarg.com/p/how-a-kalman-filter-works-in-pictures/
 */
static inline double kalmanGain(double cov1, double cov2) { return cov1 / (cov1 + cov2); }

/*
 * Returns the probability density at a point given the mean and covariance of the distribution
 */
static double probabiltyAtPoint(const double x, const double u, const double cov) {
  //     exp(- (x - u)^2 / 2 cov)
  //   ----------------------------
  //         sqrt(2 pi cov)
  return std::exp(-std::pow(x - u, 2) / (2.0 * cov)
      / (std::sqrt(2.0 * M_PI * cov)));
}

/*
 * Takes in 2 estimates and the combined estimate and calculates the
 * covariance of the new estimate to normalize it
 */
static double normalizeDavid(
  const double mean12,
  const double mean1, const double cov1,
  const double mean2, const double cov2
) {
  // Find the probabilities of the new mean in both original gaussians
  double p1_mean12 = probabiltyAtPoint(mean12, mean1, cov1);
  double p2_mean12 = probabiltyAtPoint(mean12, mean2, cov2);
  // We use the sum in quadrature of these 2 probabilities
  double p_mean12_sq = std::pow(p1_mean12, 2) + std::pow(p2_mean12, 2);

  double cov12 = 1.0 / (2.0 * M_PI * p_mean12_sq);

  // Bound the covariance to prevent blow up
  cov12 = std::min(cov12, 1e3);
  cov12 = std::max(cov12, 1e-8);

  return cov12;
}

// Update this transform with a new one, with covariances as weights
// combine covariances using David method
// If adding a systematic error is desired it should already be added in
void TransformWithCovariance::update(const TransformWithCovariance& newT) {
  if (covariance == 0) return;
  if (newT.covariance == 0) {
    *this = newT;
    return;
  }

  tf2::Vector3 p1 = transform.getOrigin();
  tf2::Quaternion q1 = transform.getRotation();
  double cov1 = covariance;

  tf2::Vector3 p2 = newT.transform.getOrigin();
  tf2::Quaternion q2 = newT.transform.getRotation();
  double cov2 = newT.covariance;

  // Calculate new mean for the position
  // Use equation 15 in article
  double k = kalmanGain(cov1, cov2);
  transform.setOrigin(p1 + k * (p2 - p1));

  // Calculate new mean for the orientation
  // Use equation 15 in article
  // https://www.bzarg.com/p/how-a-kalman-filter-works-in-pictures/
  //
  // The kalman gain should give us the weight for how far towards the new estimate to go
  // Slerp should put us in a linear frame so the kalman gain should work as is
  // Kalman gain is always [0,1] ?
  transform.setRotation(q1.slerp(q2, k).normalized());

  //
  // Do the new covariance calculations
  //

  // Do everything in a 1d space between p1 and p2
  // This should probably use proper multivariate modeling
  double mean1 = 0.0;
  double mean2 = (p2 - p1).length();
  double mean = (transform.getOrigin() - p1).length();

  // Normalize the covariances so that the area under the probabilty remains 1
  covariance = normalizeDavid(mean, mean1, cov1, mean2, cov2);
}

void TransformWithCovariance::multiply(const TransformWithCovariance& rhs) {
  // Update this transform, increasing covariance
  transform *= rhs.transform;

  // Do simple addition of the covariances
  // In a multi-variate case RMS may be more correct
  covariance += rhs.covariance;
}

TransformWithCovariance TransformWithCovariance::inverse() const {
  return TransformWithCovariance(transform.inverse(), covariance);
}
