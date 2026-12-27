#pragma once
#include "FlightModel.h"

namespace flight
{
struct Bay
{
	Vec position, up;
};

// Corners from Art/build_models.py, expressed in metres in the ship frame.
inline Bay baySlot(int slot)
{
	static constexpr Vec corners[2][4] = {
		{{13.5,76.25,-8.39},{3.5,152.25,-1.86},{-20,156.75,1.02},{-9.5,79.25,-5.46}},
		{{.5,205.25,4.15},{-9.5,282.75,15.03},{-33,286.25,17.17},{-22.5,208.25,6.33}}
	};
	const auto& c = corners[slot/2 % 2];
	const int cell = slot/4 % 20;
	const double s = (cell%10 + .5)/10, t = (cell/10 + .5)/2;
	const Vec front = c[0] + (c[1]-c[0])*s, back = c[3] + (c[2]-c[3])*s;
	Vec at = front + (back-front)*t - Vec{0,0,1.1};
	Vec up = cross(c[3]-c[0],c[1]-c[0]);
	up = up * ((up.z < 0. ? -1. : 1.)/length(up));
	if (!(slot%2)) { at.y = -at.y; up.y = -up.y; }
	return {at,up};
}
}
