#include "Body.h"

Body::Body(uint64_t mass) : m_mass(mass) , 
	m_position(Vector{0.0,0.0}), m_velocity(Vector{0.0,0.0}) , m_forces(Vector{0,0}) 
		, m_color(generateRandomColor())
{
	std::random_device rd;
	std::mt19937 gen(rd());
	std::uniform_int_distribution<> attrib(MIN_RADIUS, MAX_RADIUS);
	m_radius = attrib(gen) - 0.0f;
}

void Body::update(double dt)
{
	Vector acceleration = m_forces * (1.0 / m_mass); // F = ma -> a = F/m
	m_velocity += acceleration * dt;
	m_position += m_velocity * dt;
	clearForces();
}

void Body::applyForce(const Vector& force)
{
	m_forces += force;
}

void Body::clearForces()
{
	m_forces = Vector{ 0,0 };
}


void Body::setVelocity(const Vector& velocity)
{
	m_velocity = velocity;
}

void Body::setPosition(const Vector& position)
{
	m_position = position;
}

Vector Body::getPosition() const
{
	return m_position;
}

Vector Body::getVelocity() const
{
	return m_velocity;
}

uint64_t Body::getMass() const
{
	return m_mass;
}

ColorRGB Body::getColor() const
{
	return m_color;
}

double Body::getRadius() const
{
	return m_radius;
}

Vector Body::getSumOfForces() const
{
	return m_forces;
}



ColorRGB generateRandomColor() {
	std::random_device rd;
	std::mt19937 gen(rd());
	std::uniform_int_distribution<short> attrib(0, 255);
	return ColorRGB{
		static_cast<unsigned char>(attrib(gen)),
		static_cast<unsigned char>(attrib(gen)),
		static_cast<unsigned char>(attrib(gen))
	};
}