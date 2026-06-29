#pragma once
#include"raylib.h"
#include"Simulation.h"
#include<iostream>
#include"Converter.h"

#define DEFAULT_MASS 100

const double FORCE_DRAW_SCALE = 0.0005;
const double VELOCITY_DRAW_SCALE = 0.05;

struct VectorStyles
{
	Color color;
	Unit vectorUnit;
};

class App
{
public:
	App(size_t width, size_t height, double pixelsPerMeter);

	void runSimulation();

private:
	void DrawVectors(const Vector& pos, std::unordered_map<std::string,Vector>& forces
		, std::unordered_map<std::string,Vector>& kinematic);
	void DrawSliders();



	size_t m_windowWidth;
	size_t m_windowHeight;
	double m_pixelsPerMeter;
	Bounds m_bounds;
	Simulation m_simulator;

	float m_v0x = 10.0f;
	float m_v0y = 0.0f;
	float m_mass = 100.0f;

	bool m_visibleForceVectors;
	bool m_visibleKinematicVectors;


	bool is_paused;
};

