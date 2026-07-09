// SPDX-FileCopyrightText: 2022 Ryuichi Ueda ryuichiueda@gmail.com
// SPDX-License-Identifier: BSD-3-Clause

#include "emcl2/LikelihoodFieldMap.h"

#include "emcl2/Pose.h"

#include <algorithm>
#include <cmath>
#include <random>

namespace emcl2
{
LikelihoodFieldMap::LikelihoodFieldMap(
  const nav_msgs::msg::OccupancyGrid & map, double likelihood_range)
: penalty_enabled_(false),
  penalty_radius_(0.9),
  penalty_lateral_radius_(0.55),
  penalty_yaw_radius_(0.7853981633974483),
  penalty_factor_(0.4),
  penalty_min_acceptance_(0.03),
  penalty_max_zones_(10)
{
	width_ = map.info.width;
	height_ = map.info.height;

	origin_x_ = map.info.origin.position.x;
	origin_y_ = map.info.origin.position.y;

	resolution_ = map.info.resolution;

	for (int x = 0; x < width_; x++) {
		likelihoods_.push_back(new uint8_t[height_]);

		for (int y = 0; y < height_; y++) {
			likelihoods_[x][y] = 0;
		}
	}

	for (int x = 0; x < width_; x++) {
		for (int y = 0; y < height_; y++) {
			int v = map.data[x + y * width_];
			if (v > 50) {
				setLikelihood(x, y, likelihood_range);
			} else if (0 <= v && v <= 50) {
				free_cells_.push_back(std::pair<int, int>(x, y));
			}
		}
	}

	//normalize();
}

LikelihoodFieldMap::~LikelihoodFieldMap()
{
	for (auto & e : likelihoods_) {
		delete[] e;
	}
}

uint8_t LikelihoodFieldMap::likelihood(double x, double y)
{
	int ix = static_cast<int>(floor((x - origin_x_) / resolution_));
	int iy = static_cast<int>(floor((y - origin_y_) / resolution_));

	if (ix < 0 || iy < 0 || ix >= width_ || iy >= height_) {
		return 0.0;
	}

	return likelihoods_[ix][iy];
}

void LikelihoodFieldMap::setLikelihood(int x, int y, double range)
{
	int cell_num = static_cast<int>(ceil(range / resolution_));
	std::vector<uint8_t> weights;
	for (int i = 0; i <= cell_num; i++) {
		weights.push_back(static_cast<int>(255*(1.0 - static_cast<double>(i) / cell_num)));
	}

	for (int i = -cell_num; i <= cell_num; i++) {
		for (int j = -cell_num; j <= cell_num; j++) {
			if (i + x >= 0 && j + y >= 0 && i + x < width_ && j + y < height_) {
				likelihoods_[i + x][j + y] = std::max(
				  likelihoods_[i + x][j + y],
				  std::min(weights[abs(i)], weights[abs(j)]));
			}
		}
	}
}

/*
void LikelihoodFieldMap::normalize(void)
{
	uint8_t maximum = 0;
	for (int x = 0; x < width_; x++) {
		for (int y = 0; y < height_; y++) {
			maximum = std::max(likelihoods_[x][y], maximum);
		}
	}

	for (int x = 0; x < width_; x++) {
		for (int y = 0; y < height_; y++) {
			likelihoods_[x][y] /= maximum;
		}
	}
}
*/

void LikelihoodFieldMap::drawFreePoses(int num, std::vector<Pose> & result)
{
	std::random_device seed_gen;
	std::mt19937 engine{seed_gen()};
	std::uniform_real_distribution<double> probability_dist(0.0, 1.0);

	if (free_cells_.empty()) {
		return;
	}

	std::uniform_int_distribution<size_t> cell_dist(0, free_cells_.size() - 1);

	int attempts = 0;
	const int max_attempts = std::max(num * 200, 1000);
	while (static_cast<int>(result.size()) < num && attempts++ < max_attempts) {
		const auto & c = free_cells_[cell_dist(engine)];
		Pose p;
		p.x_ = c.first * resolution_ + resolution_ * rand() / RAND_MAX + origin_x_;
		p.y_ = c.second * resolution_ + resolution_ * rand() / RAND_MAX + origin_y_;
		p.t_ = 2 * M_PI * rand() / RAND_MAX - M_PI;
		if (probability_dist(engine) > poseAcceptanceProbability(p)) {
			continue;
		}
		result.push_back(p);
	}

	while (static_cast<int>(result.size()) < num) {
		const auto & c = free_cells_[cell_dist(engine)];
		Pose p;
		p.x_ = c.first * resolution_ + resolution_ * rand() / RAND_MAX + origin_x_;
		p.y_ = c.second * resolution_ + resolution_ * rand() / RAND_MAX + origin_y_;
		p.t_ = 2 * M_PI * rand() / RAND_MAX - M_PI;
		result.push_back(p);
	}
}

void LikelihoodFieldMap::setPenaltySettings(
  bool enabled, double radius, double lateral_radius, double yaw_radius, double factor,
  double min_acceptance, int max_zones)
{
	penalty_enabled_ = enabled;
	penalty_radius_ = std::max(radius, resolution_);
	penalty_lateral_radius_ = std::max(lateral_radius, resolution_);
	penalty_yaw_radius_ = std::min(std::max(yaw_radius, 1e-3), M_PI);
	penalty_factor_ = std::min(std::max(factor, 0.0), 1.0);
	penalty_min_acceptance_ = std::min(std::max(min_acceptance, 0.0), 1.0);
	penalty_max_zones_ = std::max(max_zones, 0);
	if (!penalty_enabled_) {
		penalty_zones_.clear();
	}
}

void LikelihoodFieldMap::addPenaltyZone(double x, double y, double t)
{
	if (!penalty_enabled_ || penalty_max_zones_ <= 0) {
		return;
	}

	t = normalizeAngle(t);
	for (auto & zone : penalty_zones_) {
		const double dx = zone.x - x;
		const double dy = zone.y - y;
		const double dt = fabs(normalizeAngle(zone.t - t));
		if (sqrt(dx * dx + dy * dy) <= penalty_radius_ && dt <= penalty_yaw_radius_) {
			const double count = static_cast<double>(zone.count);
			zone.x = (zone.x * count + x) / (count + 1.0);
			zone.y = (zone.y * count + y) / (count + 1.0);
			const double sin_sum = sin(zone.t) * count + sin(t);
			const double cos_sum = cos(zone.t) * count + cos(t);
			zone.t = atan2(sin_sum, cos_sum);
			zone.count++;
			return;
		}
	}

	penalty_zones_.push_back({x, y, t, 1});
	if (static_cast<int>(penalty_zones_.size()) > penalty_max_zones_) {
		penalty_zones_.erase(penalty_zones_.begin());
	}
}

void LikelihoodFieldMap::clearPenaltyZones(void)
{
	penalty_zones_.clear();
}

bool LikelihoodFieldMap::penaltyEnabled(void) const
{
	return penalty_enabled_;
}

const std::vector<LikelihoodFieldMap::PenaltyZone> & LikelihoodFieldMap::penaltyZones(void) const
{
	return penalty_zones_;
}

double LikelihoodFieldMap::penaltyRadius(void) const
{
	return penalty_radius_;
}

double LikelihoodFieldMap::penaltyLateralRadius(void) const
{
	return penalty_lateral_radius_;
}

double LikelihoodFieldMap::penaltyYawRadius(void) const
{
	return penalty_yaw_radius_;
}

double LikelihoodFieldMap::penaltyAcceptanceForCount(int count) const
{
	if (!penalty_enabled_ || count <= 0) {
		return 1.0;
	}
	return std::max(penalty_min_acceptance_, pow(penalty_factor_, count));
}

double LikelihoodFieldMap::poseAcceptanceProbability(const Pose & pose) const
{
	if (!penalty_enabled_ || penalty_zones_.empty()) {
		return 1.0;
	}

	double probability = 1.0;
	for (const auto & zone : penalty_zones_) {
		const double dx = pose.x_ - zone.x;
		const double dy = pose.y_ - zone.y;
		const double cos_yaw = cos(zone.t);
		const double sin_yaw = sin(zone.t);
		const double forward = cos_yaw * dx + sin_yaw * dy;
		const double lateral = -sin_yaw * dx + cos_yaw * dy;
		const double position_metric =
		  (forward * forward) / (penalty_radius_ * penalty_radius_) +
		  (lateral * lateral) / (penalty_lateral_radius_ * penalty_lateral_radius_);
		const double yaw_metric =
		  fabs(normalizeAngle(pose.t_ - zone.t)) / penalty_yaw_radius_;
		if (position_metric > 1.0 || yaw_metric > 1.0) {
			continue;
		}

		const double zone_acceptance = penaltyAcceptanceForCount(zone.count);
		const double influence = exp(-0.5 * (position_metric + yaw_metric * yaw_metric));
		probability *= 1.0 - influence * (1.0 - zone_acceptance);
	}
	return std::max(penalty_min_acceptance_, probability);
}

double LikelihoodFieldMap::normalizeAngle(double t) const
{
	while (t > M_PI) {
		t -= 2.0 * M_PI;
	}
	while (t < -M_PI) {
		t += 2.0 * M_PI;
	}
	return t;
}

}  // namespace emcl2
