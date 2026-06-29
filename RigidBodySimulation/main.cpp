#define RAYGUI_IMPLEMENTATION
#include "raygui.h"
#include<iostream>
#include"App.h"



int main(int argc, const char** argv)
{
	App app(1000, 800, 100.0);
	app.runSimulation();
	return 0;
}