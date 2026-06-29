#pragma once
#include"Vector.h"
#include"Body.h"
#include<algorithm>


class Forces
{
public:
	static Vector gravity(const Body& body,double g,double pixelsPerMeter);
	static Vector airResistance(const Body& body, double dragCoefficent);
	static Vector friction(const Body& body, double mew, double normalForce,double dt);
	static Vector normal(const Body& body,double g,double pixelsPerMeter);
};

