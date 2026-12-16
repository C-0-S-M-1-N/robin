#include "VexLib/Localizer.hpp"
#include "VexLib/TwoWheelLocalizer.hpp"
#include "VexLib/Units.hpp"
#include <cmath>

namespace VexLib{
	
TwoWheelLocalizer::TwoWheelLocalizer(const Pose2D& paralelWheelPosition, 
					  const Pose2D& perpendicularWheelPosition, 
					  const std::function<double(AngleUnits)>& getangle,
					  const std::function<double(DistanceUnits)>& getdX,
					  const std::function<double(DistanceUnits)>& getdY):
		parallelWheelPos{paralelWheelPosition},
		perpendicularWheelPos{perpendicularWheelPosition},
		getAngle{std::move(getangle)},
		getDX{std::move(getdX)},
		getDY{std::move(getdY)}{}


Pose2D TwoWheelLocalizer::getEstimatedPose(DistanceUnits d, AngleUnits a){
	return Pose2D(
		convertDistance(lastPose.distUnit, d, lastPose.x),
		convertDistance(lastPose.distUnit, d, lastPose.y),
		convertAngles(lastPose.angleUnits, a, lastPose.h),
		d,
		a
	);
}

#define CDU currentPos.distUnit
#define CAU currentPos.angleUnits

// note: maybe in the future we will not use std's implementation for sine and cosine in order to get faster results
// TODO: add constant acceleration estimation (i hope not)
void TwoWheelLocalizer::update(){
	using std::sin;
	using std::cos;
	Pose2D currentPos = this->getEstimatedPose();
	double heading = getAngle(VexLib::AngleUnits::rad);
	double dH = heading - currentPos.getH(VexLib::rad);

	while(dH < -M_PI) dH += 2 * M_PI;
	while(dH > M_PI) dH -= 2 * M_PI;

	double strf = getDY(CDU) + parallelWheelPos.getX(CDU) * dH;
	double fwd = getDX(CDU) - perpendicularWheelPos.getX(CDU) * dH;
	Pose2D dpose;
	
	if(fabs(dH) <= VexLib::convertAngles(VexLib::AngleUnits::deg, CAU, 5)){
		//hotfix:
		double midH = heading - dH / 2.0;
		midH = heading;
		// linear estimation for near linear movement
		dpose = Pose2D(
				fwd * cos(midH) - strf * sin(midH),
				fwd * sin(midH) + strf * cos(midH),
				dH,
				CDU,
				VexLib::AngleUnits::rad
		);
	} else {
		// 2nd order estimation (asume constant velocity on both movement and spin)
	    
        double diffSin = sin(heading) - sin(currentPos.getH(VexLib::rad));
        double sumCos = cos(heading) + cos(currentPos.getH(VexLib::rad));
        double diffCos = cos(heading) - cos(currentPos.getH(VexLib::rad));

        dpose = Pose2D(
                fwd / dH * diffSin + strf / dH * sumCos,
                strf / dH * diffSin - fwd / dH * diffCos,
				dH,
				CDU,
				VexLib::AngleUnits::rad
		);
	}
	Pose2D sp = currentPos + dpose;
	sp.h = VexLib::convertAngles(VexLib::AngleUnits::rad, CAU, heading);
	setPosition(sp);
}

#undef CUD
#undef CAU


}; // namespace VexLib
 
/*
 * Implementation details:
 *
 * * * * * linear estimation: * * * * *
 *
 * start from adding to the current position the velocity that the robot is heading:
 *
 * x += dV_x * dt (= dx);
 * y += dV_y * dt (= dy);
 *
 * now we need to compute the velocities
 *
 * dV_x = dx / dt = velocity from the forward dead wheel encoder rotated at the current robot angle (so that we change the reference frame from robot-centric to field-centric)
 *
 * dx / dt = dFwd / dt * cos(heading) - dLat / dt * sin(heading)
 * (analog for dy)
 * dy / dt = dFwd / dt * sin(heading) + dLat / dt * sin(heading)
 * 
 * (matrix form)
 * (dx / dt) = (dFwd / dt) (cos(heading)  -sin(heading))
 * (dy / dt)   (dLat / dt) (sin(heading)   cos(heading))
 *
 * now just multiply everything by dt and we get the linear aproximation dx, dy
 *
 *
 * * * * * constant velocity arc based estimation: * * * * *
 *
 * assume that the robot spins and moves with constant velocities (and for small periods of time (ie ~0.5ms) it aproximates quite good!)
 * continueing from where we left on linear estimation without multiplying by dt (since we dont know dt as it can be any arbitrary value)
 *
 * (note: dVar is the change of Var in one loop-time)
 *
 * (dx / dt) (t) = (dFwd / dt) (cos(dH/dt * t + heading)  -sin(dH/dt * t + heading))
 * (dy / dt)       (dLat / dt) (sin(dH/dt * t + heading)   cos(dH/dt * t + heading))
 *
 * to get dx and dy we will integrate from 0 to T in order to get the current distances that the bot made since last looptime (remember that everything is in reference to the last frame)
 *
 * dx(dt) = dFwd / dt * dt / dH * sin(dH/dt * t + heading) - dLat / dt * dt / dH * cos(dH / dt * t + heading) from 0 to dt
 * dx(dt) = dFwd / dH * (-cos(dH/dt * T + heading) + cos(heading)) + dLat / dH * (cos(dH / dt * T + heading) - cos(heading))
 * analog for dy
 *
 * * * * * higher order estimations * * * * *
 *
 * as we assumed constant velocity we can also assume constant acceleration, jerk, snap, crackle, pop, ...
 * the ideea is the same
 *
 * Fwd(t) = pop * t^6 + crackle*t^5 + snap * t^4 + jerk * t^3 + acceleration * t^2 + velocity * t + 0
 * Lat(t) = pop * t^6 + crackle*t^5 + snap * t^4 + jerk * t^3 + acceleration * t^2 + velocity * t + 0
 * H(t) = pop * t^6 + crackle*t^5 + snap * t^4 + jerk * t^3 + acceleration * t^2 + velocity * t + 0
 *
 * dx(t) / dt = dFwd(t) / dt * cos(H(t)) + dLat(t) / dt * sin(H(t))
 * aproximate dx(dt) (since we can't solve the integral for any constant restriction movement other than velocity) with simpson's rule
 * but to do this we also need to explicitly find all constants (pop, crackle, snap, jerk, acceleration, velocity) to find the polynom for expressing position, 
 * to do this we can use the LIP (Lagrange Interpolation polinom) by remembering the last n values (dFwd, dLat, dH, dt) and doing partial sums to get the "true" points
 * in order to interpolate.
 * 
 *
 * */
