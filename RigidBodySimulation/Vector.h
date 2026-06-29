#pragma once
#include<cmath>
#include<ostream>

#ifndef PI
#define PI 3.14159265358979323846
#endif

struct Vector
{
	double x;
	double y;


	Vector operator+(const Vector& other) const
	{
		return { x + other.x,y + other.y };
	}

	Vector operator*(double scalar) const
	{
		return { x * scalar,y * scalar };
	}

	Vector& operator+=(const Vector& other)
	{
		x += other.x;
		y += other.y;
		return *this;
	}

	double dot(const Vector& other) const
	{
		return x * other.x + y * other.y;
	}


	// calculate the magnitude of the vector
	double magnitude() const
	{
		return sqrt(x * x + y * y);
	}


	Vector Normalize() const
	{
		double len = magnitude();
		return (len > 0.0f) ? Vector{ x / len, y / len } : Vector{ 0.0f, 0.0f };
	}

	Vector operator-(const Vector& v) const { return { x - v.x, y - v.y }; }

	// get angle of the vector
	double angle()
	{
		return std::atan2(y , x);
	}

	friend std::ostream& operator<<(std::ostream& os, Vector& p)
	{
		os << "Magnitude: " << p.magnitude() <<" ,angle: " << p.angle() * (180.0 / PI);
		return os;

	}

	double distance(const Vector& other) const
	{
		return sqrt((x - other.x) * (x - other.x) + (y - other.y) * (y - other.y));
	}
};