#pragma once
#include<cstdint>
#include <random>
#include"Vector.h"

#define MIN_RADIUS 10
#define MAX_RADIUS 50



struct ColorRGB
{
	unsigned char red;
	unsigned char green;
	unsigned char blue;
};

ColorRGB generateRandomColor();


class Body
{
public:
	Body(uint64_t mass);

	void update(double dt);
	void applyForce(const Vector& force);
	void clearForces();


	void setVelocity(const Vector& velocity);
	void setPosition(const Vector& position);


	Vector getPosition() const;
	Vector getVelocity() const;
	uint64_t getMass() const;
	ColorRGB getColor() const;
	double getRadius() const;
	Vector getSumOfForces() const;

private:
	uint64_t m_mass;
	double m_radius;


	Vector m_velocity;
	Vector m_position;
	Vector m_forces;

	ColorRGB m_color;
};

