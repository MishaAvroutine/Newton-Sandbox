#include "Simulation.h"

Simulation::Simulation(uint64_t mass, double pixelsPerMeter, const Bounds& bounds) : m_bodies(),
m_bounds(bounds), m_pixelsPerMeter(pixelsPerMeter), m_defaultBodyMass(mass) 
{
	Body body(m_defaultBodyMass);


	body.setPosition(Vector{(bounds.right - bounds.left) / 2.0, 50});
	body.setVelocity(Vector{ 10.0 * m_pixelsPerMeter, 0 });

	m_bodies.push_back(body);
}

std::vector<UpdateState> Simulation::updateSimulation(double dt, bool kinematicAndDynamicUpdate)
{
	std::vector<UpdateState> vec;
	for (auto& body : m_bodies)
	{
		vec.push_back(updateBody(body, dt,kinematicAndDynamicUpdate));
	}
	return vec;
}

void Simulation::resetSimulation(const Vector& initialVelocity, uint64_t mass)
{
	m_bodies.clear();

	Body body = Body(mass);
	body.setPosition(Vector{ (m_bounds.right - m_bounds.left) / 2.0, (m_bounds.bottom - m_bounds.top) / 2.0});
	body.setVelocity(initialVelocity);

	m_bodies.push_back(body);
}

void Simulation::addBody(const Vector& initialVelocity,uint64_t mass)
{
	Body body = Body(mass);
	body.setPosition(Vector{ (m_bounds.right - m_bounds.left) / 2.0,(m_bounds.bottom - m_bounds.top) / 2.0 });
	body.setVelocity(initialVelocity);
	m_bodies.push_back(body);
}

std::unordered_map<std::string, Vector> Simulation::applyForcesToBody(Body& body,double dt)
{
	Vector pos = body.getPosition();
	Vector vel = body.getVelocity();

	bool onGround = (pos.y + body.getRadius() >= m_bounds.bottom - 0.5);

	std::unordered_map<std::string, Vector> forces;

	forces["Mg"] = Forces::gravity(body, g, m_pixelsPerMeter);
	forces["air resistance"] = Forces::airResistance(body, DRAG_COEFFICIENT);

	double normalMagnitude = 0.0;
	if (onGround)
	{
		if (std::abs(vel.y) > RESTING_VELOCITY_THRESHOLD)
		{
			// still bouncing - impulse response, not a continuous force
			vel.y *= restitution;
			body.setVelocity(vel);
		}
		else
		{
			// resting - kill residual vertical velocity, balance gravity with normal force
			vel.y = 0;
			body.setVelocity(vel);

			Vector normal = Forces::normal(body, g, m_pixelsPerMeter);
			forces["N"] = normal;
			normalMagnitude = normal.magnitude();
		}

		// friction only matters once there's a real normal force to derive it from
		if (normalMagnitude > 0.0)
		{
			forces["fk"] = Forces::friction(body, FRICTION_COEFFICIENT, normalMagnitude, dt);
		}
	}

	// apply all forces at once to body
	for (const auto& force : forces)
	{
		body.applyForce(force.second);
	}
	return forces;
}

UpdateState Simulation::updateBody(Body& body, double dt, bool kinematicAndDynamicUpdate)
{
	std::unordered_map<std::string, Vector> forces = applyForcesToBody(body, dt);
	UpdateState state;
	state.color = body.getColor();
	state.position = body.getPosition();
	state.radius = body.getRadius();
	state.forces = forces;
	if (kinematicAndDynamicUpdate)
	{
		std::unordered_map<std::string, Vector> kinematicVectors;
		kinematicVectors["v"] = body.getVelocity();
		Vector sigmaF = body.getSumOfForces();
		// F = ma -> a = F/m
		kinematicVectors["a"] = sigmaF * (1.0 /  body.getMass());
		//kinematicVectors["Sigma F"] = sigmaF;
		state.kinematicVectors = kinematicVectors;
	}

	body.update(dt);
	detectCollisions(body);
	return state;

}

void Simulation::detectCollisions(Body& body)
{
	Vector pos = body.getPosition();
	Vector vel = body.getVelocity();
	double r = body.getRadius();

	if (pos.y + r > m_bounds.bottom)
	{
		pos.y = m_bounds.bottom - r;
		body.setPosition(pos);
	}

	if (pos.y - r < m_bounds.top)
	{
		pos.y = m_bounds.top + r;
		vel.y *= restitution;
		body.setPosition(pos);
		body.setVelocity(vel);
	}

	if (pos.x - r <= m_bounds.left)
	{
		pos.x = m_bounds.left + r;
		vel.x *= restitution;
		body.setPosition(pos);
		body.setVelocity(vel);
	}
	else if (pos.x + r >= m_bounds.right)
	{
		pos.x = m_bounds.right - r;
		vel.x *= restitution;
		body.setPosition(pos);
		body.setVelocity(vel);
	}

	for (size_t i{ 0 }; i < m_bodies.size();i++)
	{
		for (size_t j{ i + 1 }; j < m_bodies.size();j++)
		{
			if (isColliding(m_bodies[i].getPosition(), m_bodies[j].getPosition() // collision detected
				, m_bodies[i].getRadius(),m_bodies[j].getRadius()))
			{
				resolveBodyToBodyCollision(m_bodies[i], m_bodies[j]);
			}
		}
	}

}

void Simulation::resolveBodyToBodyCollision(Body& bodyA, Body& bodyB)
{
	Vector normal = (bodyB.getPosition() - bodyA.getPosition()).Normalize();
	double e = std::abs(restitution);

	Vector relativeVelocity = bodyB.getVelocity() - bodyA.getVelocity();
	double velAlongNormal = relativeVelocity.dot(normal);

	if (velAlongNormal > 0) return;

	double invMassA = 1.0 / bodyA.getMass();
	double invMassB = 1.0 / bodyB.getMass();

	double j = -(1.0 + e) * velAlongNormal / (invMassA + invMassB);

	Vector impulse = normal * j;

	bodyA.setVelocity(bodyA.getVelocity() - impulse * invMassA);
	bodyB.setVelocity(bodyB.getVelocity() + impulse * invMassB);

	double overlap = (bodyA.getRadius() + bodyB.getRadius()) - bodyA.getPosition().distance(bodyB.getPosition());
	if (overlap > 0)
	{
		Vector correction = normal * (overlap / 2.0);
		bodyA.setPosition(bodyA.getPosition() - correction);
		bodyB.setPosition(bodyB.getPosition() + correction);
	}
}

Vector Simulation::calculateNormal(const Vector& posA, const Vector& posB)
{
	Vector delta = posB - posA;
	return delta.Normalize();
}

bool Simulation::isColliding(const Vector& posA, const Vector& posB, double radiusA, double radiusB)
{
	double dx = posB.x - posA.x;
	double dy = posB.y - posA.y;
	double distSq = dx * dx + dy * dy;
	double radiiSum = radiusA + radiusB;
	return distSq < radiiSum * radiiSum;
}