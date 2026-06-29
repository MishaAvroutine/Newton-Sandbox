#include "App.h"
#include "raygui.h"

App::App(size_t width, size_t height, double pixelsPerMeter) : m_pixelsPerMeter(pixelsPerMeter)
, m_windowWidth(width), m_windowHeight(height) , m_bounds(Bounds{0.0f,m_windowWidth - 0.0f, 0.0, m_windowHeight * 0.8})
	, m_simulator(DEFAULT_MASS,m_pixelsPerMeter,m_bounds) , m_visibleForceVectors(false) , m_visibleKinematicVectors(false)
	, is_paused(true)
{
}

void App::runSimulation()
{
	InitWindow(static_cast<int>(m_windowWidth), static_cast<int>(m_windowHeight), "GravitySimulation");
	SetTargetFPS(120);

	std::vector<UpdateState> states;
	while (!WindowShouldClose())
	{
		double dt = GetFrameTime();

		if (!is_paused)
		{
			states = m_simulator.updateSimulation(dt,m_visibleKinematicVectors);
		}



		if (IsKeyDown(KEY_R))
		{
			m_simulator.resetSimulation(Vector{ m_v0x, m_v0y }, (uint64_t)m_mass);
		}
		else if (IsKeyPressed(KEY_S))
		{
			m_simulator.addBody(Vector{ m_v0x, m_v0y }, (uint64_t)m_mass);
		}
		else if (IsKeyPressed(KEY_SPACE))
		{
			is_paused = !is_paused;
		}

		BeginDrawing();
		ClearBackground(RAYWHITE);
		DrawLine(0,static_cast<int>(m_bounds.bottom), static_cast<int>(m_windowWidth), static_cast<int>(m_bounds.bottom), RED);
		DrawLine(static_cast<int>(m_bounds.right), 0, static_cast<int>(m_bounds.right), static_cast<int>(m_windowHeight), RED);
		DrawLine(static_cast<int>(m_bounds.left), 0, static_cast<int>(m_bounds.left), static_cast<int>(m_windowHeight), RED);
		DrawText("Press R to Reset Simulation\nPress S to Spawn Bodies\nPress Space to Pause/Resume",
			static_cast<int>(m_windowWidth) / 4, static_cast<int>(m_windowHeight) / 2, 30, WHITE);
		DrawSliders();

		for (auto& state : states)
		{
			ColorRGB bodyColor = state.color;
			Color raylibColor{bodyColor.red,bodyColor.green,bodyColor.blue,255};
			DrawCircle(state.position.x, state.position.y, state.radius,raylibColor);

			DrawVectors(state.position, state.forces,state.kinematicVectors);
		}




		EndDrawing();
	}

	CloseWindow();
}



void DrawArrow(Vector start, Vector end, float thickness, Color color)
{
	DrawLineEx({ (float)start.x, (float)start.y }, { (float)end.x, (float)end.y }, thickness, color);

	// direction of the line
	Vector dir = Vector{ end.x - start.x, end.y - start.y };
	double length = dir.magnitude();
	if (length < 0.0001) return; // degenerate, no arrow to draw

	Vector unitDir = dir * (1.0 / length);

	const float ARROW_HEAD_LENGTH = 12.0f;
	const float ARROW_HEAD_WIDTH = 7.0f;

	// perpendicular vector, for the base width of the triangle
	Vector perp = Vector{ -unitDir.y, unitDir.x };

	// tip of the arrowhead is exactly at 'end'
	Vector tip = end;

	// base center is back along the line from the tip
	Vector baseCenter = Vector{ end.x - unitDir.x * ARROW_HEAD_LENGTH, end.y - unitDir.y * ARROW_HEAD_LENGTH };

	// two base corners, offset perpendicular to the line
	Vector left = Vector{ baseCenter.x + perp.x * ARROW_HEAD_WIDTH, baseCenter.y + perp.y * ARROW_HEAD_WIDTH };
	Vector right = Vector{ baseCenter.x - perp.x * ARROW_HEAD_WIDTH, baseCenter.y - perp.y * ARROW_HEAD_WIDTH };

	DrawTriangle(
		{ (float)tip.x, (float)tip.y },
		{ (float)right.x, (float)right.y },
		{ (float)left.x, (float)left.y },
		color
	);
}


std::unordered_map<std::string,VectorStyles> vectorStyles
{
	{"Mg", {ORANGE, Unit::Newton} },
	{"N", {BLUE, Unit::Newton} },
	{"fk", {PURPLE, Unit::Newton} },
	{"air resistance",  {YELLOW, Unit::Newton} },
	{"v", {GREEN, Unit::MetersPerSecond} },
	{"a", {PINK, Unit::MetersPerSecondSquared} },
	{"Sigma F", {BLACK, Unit::Newton}}
};

void App::DrawVectors(const Vector& pos, std::unordered_map<std::string, Vector>& forces
	, std::unordered_map<std::string, Vector>& kinematic)
{
	const double FIXED_ARROW_LENGTH = 60.0;

	if (m_visibleForceVectors)
	{
		for (auto& [name, force] : forces)
		{
			double mag = force.magnitude();
			if (mag < 1e-6) continue;

			Vector unitDir = force * (1.0 / mag);
			Vector arrowEnd = Vector{ pos.x + unitDir.x * FIXED_ARROW_LENGTH, pos.y + unitDir.y * FIXED_ARROW_LENGTH };
			DrawArrow(pos, arrowEnd, 3.0f, vectorStyles[name].color);
			DrawText(TextFormat("%s: %.0f [N]", name.c_str(), mag / m_pixelsPerMeter), arrowEnd.x, arrowEnd.y, 14,BLACK);
		}
	}
	
	if (m_visibleKinematicVectors)
	{
		for (auto& [name, kinematicVec] : kinematic)
		{
			double mag = kinematicVec.magnitude();
			if (mag < 0.001) continue;
			Vector unitDir = kinematicVec * (1.0 / mag);
			Vector arrowEnd = Vector{ pos.x + unitDir.x * FIXED_ARROW_LENGTH, pos.y + unitDir.y * FIXED_ARROW_LENGTH };
			DrawArrow(pos, arrowEnd, 3.0f, vectorStyles[name].color);
			DrawText(TextFormat("%s: %.4f [%s]", name.c_str(), mag / m_pixelsPerMeter, Converter::unitSuffix(vectorStyles.at(name).vectorUnit)),
				arrowEnd.x, arrowEnd.y, 14, BLACK);
		}
	}
}


void App::DrawSliders()
{
	GuiSliderBar(
		Rectangle{ 50, 20, 200, 20 },
		"v0(x): ",
		TextFormat("%.1f", m_v0x),
		&m_v0x,
		-2000.0f, 2000.0f
	);

	GuiSliderBar(
		Rectangle{ 50, 50, 200, 20 },
		"v0(y): ",
		TextFormat("%.1f", m_v0y),
		&m_v0y,
		-2000.0f, 2000.0f
	);

	GuiSliderBar(
		Rectangle{ 50, 80, 200, 20 },
		"m(kg): ",
		TextFormat("%.0f", m_mass),
		&m_mass,
		1.0f, 5000.0f
	);


	GuiCheckBox(Rectangle{ 20, 110, 100, 20 },"Force Vectors",&m_visibleForceVectors);
	GuiCheckBox(Rectangle{ 20,130,100,20 }, "Kinematic Vectors", &m_visibleKinematicVectors);
}