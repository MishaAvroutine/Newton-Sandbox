#pragma once
#include"Forces.h"
#include"Body.h"
#include<unordered_map>

#define RADIUS 20.0f
#define RESTING_VELOCITY_THRESHOLD 5.0 // px/sec
#define DRAG_COEFFICIENT 0.01
#define FRICTION_COEFFICIENT 0.1

#define g 9.81
#define restitution -0.8


struct Bounds
{
	double left;
	double right;
	double top;
	double bottom;
};


struct UpdateState
{
	std::unordered_map<std::string, Vector> forces;
	std::unordered_map<std::string, Vector> kinematicVectors;
	Vector position;
	ColorRGB color;
	double radius;
};

class Simulation
{
public:
	Simulation(uint64_t mass,double pixelsPerMeter,const Bounds& bounds);

	std::vector<UpdateState> updateSimulation(double dt, bool kinematicAndDynamicUpdate);

	void resetSimulation(const Vector& initialVelocity, uint64_t mass);


	void addBody(const Vector& initialVelocity,uint64_t mass);

private:

	std::unordered_map<std::string,Vector> applyForcesToBody(Body & body, double dt);
	UpdateState updateBody(Body& body, double dt,bool kinematicAndDynamicUpdate);
	void detectCollisions(Body& body);

	void resolveBodyToBodyCollision(Body& bodyA,Body& bodyB);
	Vector calculateNormal(const Vector& posA, const Vector& posB);
	bool isColliding(const Vector& posA, const Vector& posB, double radiusA, double radiusB);

	std::vector<Body> m_bodies;

	Bounds m_bounds;
	double m_pixelsPerMeter;
	uint64_t m_defaultBodyMass;
};

