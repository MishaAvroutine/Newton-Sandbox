#include "Forces.h"

Vector Forces::gravity(const Body& body, double g, double pixelsPerMeter)
{
    return { 0.0 ,body.getMass() * g * pixelsPerMeter };
}

Vector Forces::airResistance(const Body& body, double dragCoefficent)
{
    Vector v = body.getVelocity();
    double speed = v.magnitude();

    if (speed < 0.01) return { 0,0 };

    Vector direction = v * (1.0 / speed);
    return direction * (-dragCoefficent * speed * speed);
}

Vector Forces::friction(const Body& body, double mew, double normalForce,double dt)
{
    Vector v = body.getVelocity();
    if (std::abs(v.x) < 0.01) return Vector{ 0, 0 };

    double frictionMagnitude = mew * normalForce;
    double directionSign = (v.x > 0) ? -1.0 : 1.0;

    // max force that would exactly cancel current velocity this frame
    double maxStoppingForce = std::abs(v.x) * body.getMass() / dt;
    frictionMagnitude = std::min(frictionMagnitude, maxStoppingForce);

    return Vector{ directionSign * frictionMagnitude, 0.0 };
}

Vector Forces::normal(const Body& body, double g, double pixelsPerMeter)
{
    return gravity(body, g, pixelsPerMeter) * -1;
}
