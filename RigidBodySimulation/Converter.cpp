#include "Converter.h"

const char* Converter::unitSuffix(Unit u)
{
	switch (u)
	{
	case Unit::Newton: return "N";
	case Unit::MetersPerSecond: return "m/s";
	case Unit::MetersPerSecondSquared: return "m/s^2";
	}
	return "";
}