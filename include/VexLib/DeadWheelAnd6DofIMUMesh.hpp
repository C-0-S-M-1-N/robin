#ifndef DeadWheelAnd6DofIMUMesh
#define DeadWheelAnd6DofIMUMesh

#include "VexLib/Localizer.hpp"
#include <functional>
#include <memory>

namespace VexLib{

/**
 * @description This class combines a localization and an IMU with a kalman filter in order to better aproximate the position over time
 * @brief localization + IMU meshing with kalman filter
 * */
class LocalizerWithIMU {
private:
	std::shared_ptr<Localizer> deadWheelLocalizer;
	std::function<Pose2D()> getIMUparam;

public:
	/**
	 * @brief Contructor
	 * @param std::shared_ptr<Localizer>& a valid localizer
	 * @param getIMUparam a function that returns the acceleration on x and y and the angular velocity on z axis
	 * */
	LocalizerWithIMU(std::shared_ptr<Localizer>& Localizer, const std::function<Pose2D()> getIMUparam);
	
	/**
	 * @brief call this function to update the estimate position
	 * */
	void update();


};

}; // namespace VexLib

#endif
