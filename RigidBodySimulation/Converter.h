#pragma once


enum class Unit
{
	Newton,
	MetersPerSecond,
	MetersPerSecondSquared
};


class Converter
{
public:
	static const char* unitSuffix(Unit u);
};

