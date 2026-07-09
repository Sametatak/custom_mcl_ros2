// SPDX-FileCopyrightText: 2022 Ryuichi Ueda ryuichiueda@gmail.com
// SPDX-License-Identifier: LGPL-3.0-or-later

#ifndef EMCL2__LIKELIHOODFIELDMAP_H_
#define EMCL2__LIKELIHOODFIELDMAP_H_

#include "emcl2/Pose.h"
#include "emcl2/Scan.h"

#include <nav_msgs/msg/occupancy_grid.hpp>

#include <utility>
#include <vector>

namespace emcl2
{
class LikelihoodFieldMap
{
      public:
	struct PenaltyZone
	{
		double x;
		double y;
		double t;
		int count;
	};

	LikelihoodFieldMap(const nav_msgs::msg::OccupancyGrid & map, double likelihood_range);
	~LikelihoodFieldMap();

	void setLikelihood(int x, int y, double range);
	uint8_t likelihood(double x, double y);
	void setPenaltySettings(
	  bool enabled, double radius, double lateral_radius, double yaw_radius, double factor,
	  double min_acceptance, int max_zones);
	void addPenaltyZone(double x, double y, double t);
	void clearPenaltyZones(void);
	bool penaltyEnabled(void) const;
	const std::vector<PenaltyZone> & penaltyZones(void) const;
	double penaltyRadius(void) const;
	double penaltyLateralRadius(void) const;
	double penaltyYawRadius(void) const;
	double penaltyAcceptanceForCount(int count) const;

	std::vector<uint8_t *> likelihoods_;
	int width_;
	int height_;

	double resolution_;
	double origin_x_;
	double origin_y_;

	void drawFreePoses(int num, std::vector<Pose> & result);

      private:
	std::vector<std::pair<int, int>> free_cells_;
	std::vector<PenaltyZone> penalty_zones_;
	bool penalty_enabled_;
	double penalty_radius_;
	double penalty_lateral_radius_;
	double penalty_yaw_radius_;
	double penalty_factor_;
	double penalty_min_acceptance_;
	int penalty_max_zones_;

	void normalize(void);
	double poseAcceptanceProbability(const Pose & pose) const;
	double normalizeAngle(double t) const;
};

}  // namespace emcl2

#endif	// EMCL2__LIKELIHOODFIELDMAP_H_
