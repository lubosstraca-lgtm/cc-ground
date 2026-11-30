#pragma once
// Synthetic SLAM-like test scenes with known terrain for the ground classification.
#include <array>
#include <cmath>
#include <cstdint>
#include <functional>
#include <random>
#include <string>
#include <vector>

namespace scenes
{

enum Cat : uint8_t
{
	C_GROUND = 0, // on the terrain surface (truth ground)
	C_LOW,        // low vegetation / litter 0.02 .. 0.2 m above the terrain (ambiguous, not scored)
	C_OBJECT,     // walls, cars, trunks, shrubs, logs, furniture ... (must not be ground)
	C_NOISE,      // noise / reflections below the terrain (must not be ground)
	C_GHOST       // mirror ghosts marked as noise class 7 (excluded)
};

struct Scene
{
	std::string name;
	std::vector<float> xyz, nrm;
	std::vector<uint8_t> cat;
	std::vector<std::array<double, 3>> traj;
	std::function<double(double, double)> terrain; // true terrain height (may be NaN where undefined)
	size_t size() const { return cat.size(); }
};

struct Builder
{
	Scene& s;
	std::mt19937 rng;
	std::normal_distribution<float> N;
	Builder(Scene& sc, unsigned seed, float sigma = 0.006f) : s(sc), rng(seed), N(0.f, sigma) {}
	void add(double x, double y, double z, double nx, double ny, double nz, Cat c)
	{
		s.xyz.insert(s.xyz.end(), {float(x) + N(rng), float(y) + N(rng), float(z) + N(rng)});
		const double l = std::sqrt(nx * nx + ny * ny + nz * nz);
		s.nrm.insert(s.nrm.end(), {float(nx / l), float(ny / l), float(nz / l)});
		s.cat.push_back(c);
	}
	void ground(double x, double y)
	{
		const double z = s.terrain(x, y);
		const double e = 0.01;
		const double gx = (s.terrain(x + e, y) - s.terrain(x - e, y)) / (2 * e), gy = (s.terrain(x, y + e) - s.terrain(x, y - e)) / (2 * e);
		// right at a step of the terrain (terrace edge) the point is neither clearly up nor down
		add(x, y, z, -gx, -gy, 1, std::hypot(gx, gy) > 3 ? C_LOW : C_GROUND);
	}
	double U(double a, double b) { return std::uniform_real_distribution<double>(a, b)(rng); }
	void randomDir(double& nx, double& ny, double& nz)
	{
		nx = U(-1, 1), ny = U(-1, 1), nz = U(-1, 1);
	}
};

// ------------------------------------------------------------------ 1. building on sloped terrain
inline Scene building()
{
	Scene s;
	s.name = "building";
	s.terrain = [](double x, double y) { return 0.06 * x + 0.25 * std::sin(y / 2.5) + 0.1 * std::cos(x / 1.7); };
	Builder b(s, 7, 0.004f);
	const double bx0 = 0, bx1 = 10, by0 = 0, by1 = 6, roof = 8.0, h = 0.03;
	for (double x = -10; x <= 20; x += h)
		for (double y = -10; y <= 16; y += h)
			if (!(x > bx0 - 0.01 && x < bx1 + 0.01 && y > by0 - 0.01 && y < by1 + 0.01))
				b.ground(x, y);
	auto wall = [&](double xa, double ya, double xb, double yb, double nx, double ny) {
		const double L = std::hypot(xb - xa, yb - ya);
		for (double t = 0; t <= L; t += h)
		{
			const double x = xa + (xb - xa) * t / L, y = ya + (yb - ya) * t / L;
			for (double z = s.terrain(x, y) + 0.01; z <= roof; z += h)
				b.add(x, y, z, nx, ny, 0, C_OBJECT);
		}
	};
	wall(bx0, by0, bx1, by0, 0, -1);
	wall(bx1, by0, bx1, by1, 1, 0);
	wall(bx1, by1, bx0, by1, 0, 1);
	wall(bx0, by1, bx0, by0, -1, 0);
	// car 4.5 x 1.8 x 1.5
	for (double x = 13; x <= 17.5; x += h)
		for (double y = 2; y <= 3.8; y += h)
			b.add(x, y, s.terrain(x, y) + 1.5, 0, 0, 1, C_OBJECT);
	for (double x = 13; x <= 17.5; x += h)
		for (double z = 0.3; z <= 1.5; z += h)
		{
			b.add(x, 2, s.terrain(x, 2) + z, 0, -1, 0, C_OBJECT);
			b.add(x, 3.8, s.terrain(x, 3.8) + z, 0, 1, 0, C_OBJECT);
		}
	// bench 2 x 0.5 at 0.45 m, curb-like plinth 0.25 m (3 x 0.4 m)
	for (double x = -6; x <= -4; x += h)
		for (double y = 8; y <= 8.5; y += h)
			b.add(x, y, s.terrain(x, y) + 0.45, 0, 0, 1, C_OBJECT);
	// noise below the terrain
	for (int i = 0; i < 300; ++i)
	{
		const double x = b.U(-10, 20), y = b.U(-10, 16);
		b.add(x, y, s.terrain(x, y) - 0.6, 0.3, 0.2, 1, C_NOISE);
	}
	for (double x = -9; x <= 19; x += 0.2)
		s.traj.push_back({x, -3.0, s.terrain(x, -3.0) + 1.2});
	return s;
}

// ------------------------------------------------------------------ 2. forest
inline Scene forest()
{
	Scene s;
	s.name = "forest";
	// hilly slope with a gully (1.5 m deep) and micro-relief
	s.terrain = [](double x, double y) {
		double z = 0.18 * x + 2.0 * std::sin(x / 12.0) * std::cos(y / 9.0) + 0.06 * std::sin(x * 1.3 + 0.7) * std::cos(y * 1.1);
		const double d = std::fabs(y - (30 + 0.2 * x));
		if (d < 2.5)
			z -= 1.5 * (1 - d / 2.5);
		return z;
	};
	Builder b(s, 11, 0.008f);
	const double W = 60, h = 0.05;
	// shrubs: dense patches, the ground under them is mostly hidden
	struct Shrub
	{
		double x, y, r, top;
	};
	std::vector<Shrub> shrubs;
	for (int i = 0; i < 30; ++i)
		shrubs.push_back({b.U(3, W - 3), b.U(3, W - 3), b.U(0.8, i < 5 ? 5.0 : 2.5), b.U(0.5, 2.2)});
	auto inShrub = [&](double x, double y) {
		for (const Shrub& q : shrubs)
			if (std::hypot(x - q.x, y - q.y) < q.r)
				return true;
		return false;
	};
	for (double x = 0; x <= W; x += h)
		for (double y = 0; y <= W; y += h)
		{
			if (inShrub(x, y) && b.U(0, 1) > 0.2)
				continue; // hidden under the shrub
			b.ground(x, y);
			// grass / leaf litter on a part of the ground
			if (b.U(0, 1) < 0.15)
			{
				double nx, ny, nz;
				b.randomDir(nx, ny, nz);
				b.add(x, y, s.terrain(x, y) + b.U(0.03, 0.18), nx, ny, nz, C_LOW);
			}
		}
	for (const Shrub& q : shrubs)
	{
		const int m = int(800 * q.r * q.r * q.top);
		for (int k = 0; k < m; ++k)
		{
			const double a = b.U(0, 6.2832), rr = q.r * std::sqrt(b.U(0, 1));
			const double x = q.x + rr * std::cos(a), y = q.y + rr * std::sin(a);
			if (x < 0 || y < 0 || x > W || y > W)
				continue;
			const double z = s.terrain(x, y) + b.U(0.2, q.top) * (1 - 0.5 * rr / q.r);
			double nx, ny, nz;
			b.randomDir(nx, ny, nz);
			b.add(x, y, z, nx, ny, nz, C_OBJECT);
		}
	}
	// trees: stems + crowns
	for (int t = 0; t < 90; ++t)
	{
		const double cx = b.U(1, W - 1), cy = b.U(1, W - 1), r = b.U(0.1, 0.4), H = b.U(14, 26);
		const double z0 = s.terrain(cx, cy);
		// root collar: the stem widens to 1.6 r in the lowest 0.4 m
		for (double z = 0.02; z < 8; z += 0.04)
		{
			const double rz = z < 0.4 ? r * (1.6 - 1.5 * z) : r;
			for (double a = 0; a < 6.2832; a += 0.04 / rz)
				b.add(cx + rz * std::cos(a), cy + rz * std::sin(a), z0 + z, std::cos(a), std::sin(a), 0, C_OBJECT);
		}
		for (int k = 0; k < 2500; ++k)
		{
			const double zz = b.U(8, H), rr = (H - zz) * 0.35 * std::sqrt(b.U(0, 1)), a = b.U(0, 6.2832);
			double nx, ny, nz;
			b.randomDir(nx, ny, nz);
			b.add(cx + rr * std::cos(a), cy + rr * std::sin(a), z0 + zz, nx, ny, nz, C_OBJECT);
		}
	}
	// fallen logs lying on the ground
	for (int l = 0; l < 10; ++l)
	{
		const double x0 = b.U(5, W - 10), y0 = b.U(5, W - 10), a = b.U(0, 3.14), r = b.U(0.15, 0.35), L = b.U(4, 9);
		for (double t = 0; t < L; t += 0.04)
		{
			const double x = x0 + t * std::cos(a), y = y0 + t * std::sin(a), zc = s.terrain(x, y) + r;
			for (double f = 0; f < 3.1416; f += 0.04 / r)
			{
				const double ox = -std::sin(a) * std::cos(f) * r, oy = std::cos(a) * std::cos(f) * r, oz = std::sin(f) * r;
				if (zc + oz - s.terrain(x + ox, y + oy) < 0.08)
					continue;
				b.add(x + ox, y + oy, zc + oz, ox, oy, oz, C_OBJECT);
			}
		}
	}
	// noise below the ground
	for (int i = 0; i < 2000; ++i)
	{
		const double x = b.U(0, W), y = b.U(0, W);
		b.add(x, y, s.terrain(x, y) - b.U(0.4, 1.5), 0, 0, 1, C_NOISE);
	}
	for (double t = 0; t < 1; t += 0.001)
	{
		const double x = 5 + 50 * t, y = 30 + 22 * std::sin(t * 9.0);
		s.traj.push_back({x, y, s.terrain(x, y) + 1.3});
	}
	return s;
}

// ------------------------------------------------------------------ 3. terraces / retaining walls
inline Scene terraces()
{
	Scene s;
	s.name = "terraces";
	// lower yard z = 0.02 x; upper terrace (x > 15) 1.6 m higher; small terrace 3 x 3 m at 1.0 m
	auto upper = [](double x, double) { return x > 15; };
	auto small = [](double x, double y) { return x > 4 && x < 7 && y > 12 && y < 15; };
	s.terrain = [=](double x, double y) {
		double z = 0.02 * x;
		if (upper(x, y))
			z += 1.6;
		else if (small(x, y))
			z += 1.0;
		return z;
	};
	Builder b(s, 21, 0.005f);
	const double h = 0.04;
	for (double x = 0; x <= 30; x += h)
		for (double y = 0; y <= 20; y += h)
			b.ground(x, y);
	// retaining wall faces
	for (double y = 0; y <= 20; y += h)
		for (double z = 0.02; z < 1.58; z += h)
			b.add(15, y, 0.3 + z, -1, 0, 0, C_OBJECT);
	for (double t = 0; t <= 3; t += h)
		for (double z = 0.02; z < 0.98; z += h)
		{
			b.add(4 + t, 12, 0.02 * (4 + t) + z, 0, -1, 0, C_OBJECT);
			b.add(7, 12 + t, 0.14 + z, 1, 0, 0, C_OBJECT);
		}
	// a parked van on the lower yard (5 x 2 x 2.2 m) and a kiosk on the upper terrace (3 x 3 x 2.5)
	auto box = [&](double x0, double y0, double dx, double dy, double H) {
		for (double x = x0; x <= x0 + dx; x += h)
			for (double y = y0; y <= y0 + dy; y += h)
				b.add(x, y, s.terrain(x, y) + H, 0, 0, 1, C_OBJECT);
		for (double t = 0; t <= dx; t += h)
			for (double z = 0.3; z <= H; z += h)
			{
				b.add(x0 + t, y0, s.terrain(x0 + t, y0) + z, 0, -1, 0, C_OBJECT);
				b.add(x0 + t, y0 + dy, s.terrain(x0 + t, y0 + dy) + z, 0, 1, 0, C_OBJECT);
			}
	};
	box(8, 3, 5, 2, 2.2);
	box(22, 8, 3, 3, 2.5);
	for (double x = 1; x <= 29; x += 0.2)
		s.traj.push_back({x, 7, s.terrain(x, 7) + 1.2});
	for (double y = 7; y <= 13.5; y += 0.2)
		s.traj.push_back({5.5, y, s.terrain(5.5, y) + 1.2});
	return s;
}

// ------------------------------------------------------------------ 4. embankment, road, curbs, ditch
inline Scene embankment()
{
	Scene s;
	s.name = "embankment";
	// field at 0; embankment 1:1.5 up to 3 m; road on top (8 m) with 15 cm curbs + sidewalks; ditch
	s.terrain = [](double x, double) {
		if (x < 10)
		{
			const double d = std::fabs(x - 5);
			return d < 1.5 ? -0.8 * (1 - d / 1.5) : 0.0; // ditch
		}
		if (x < 14.5)
			return (x - 10) / 1.5;
		if (x < 16.5)
			return 3.0 + 0.15; // sidewalk
		if (x < 24.5)
			return 3.0 + 0.02 * (1 - std::fabs(x - 20.5) / 4.0); // road with a crown
		if (x < 26.5)
			return 3.15;
		if (x < 31)
			return 3.0 - (x - 26.5) / 1.5;
		return 0.0;
	};
	Builder b(s, 31, 0.005f);
	const double h = 0.03;
	for (double x = 0; x <= 40; x += h)
		for (double y = 0; y <= 15; y += h)
			b.ground(x, y);
	// curb faces (vertical 15 cm)
	for (double y = 0; y <= 15; y += h)
		for (double z = 0.01; z < 0.14; z += 0.02)
		{
			b.add(16.5, y, 3.0 + z, 1, 0, 0, C_LOW);
			b.add(24.5, y, 3.0 + z, -1, 0, 0, C_LOW);
		}
	for (double y = 1; y <= 14; y += 0.2)
		s.traj.push_back({20, y, 4.2});
	for (double y = 1; y <= 14; y += 0.2)
		s.traj.push_back({3, y, 1.2});
	return s;
}

// ------------------------------------------------------------------ 5. interior with a mirror
inline Scene interior(bool markGhosts)
{
	Scene s;
	s.name = markGhosts ? "interior+ghost(7)" : "interior+ghost";
	s.terrain = [](double, double) { return 0.0; };
	Builder b(s, 41, 0.005f);
	const double h = 0.03;
	for (double x = 0; x <= 12; x += h)
		for (double y = 0; y <= 8; y += h)
			b.ground(x, y);
	for (double x = 0; x <= 12; x += h)
		for (double z = 0.01; z <= 3; z += h)
		{
			b.add(x, 0, z, 0, 1, 0, C_OBJECT);
			b.add(x, 8, z, 0, -1, 0, C_OBJECT);
		}
	// furniture: table 2 x 1 at 0.75, cabinet 1 x 0.6 x 2, sofa 2 x 0.9 at 0.45
	auto top = [&](double x0, double y0, double dx, double dy, double H) {
		for (double x = x0; x <= x0 + dx; x += h)
			for (double y = y0; y <= y0 + dy; y += h)
				b.add(x, y, H, 0, 0, 1, C_OBJECT);
	};
	top(3, 3, 2, 1, 0.75);
	top(9, 1, 1, 0.6, 2.0);
	top(6, 6, 2, 0.9, 0.45);
	// mirror ghost: the room seen in a wall mirror appears as a 3 x 2 m floor 0.9 m below the floor
	for (double x = 8; x <= 11; x += h)
		for (double y = 4; y <= 6; y += h)
			b.add(x, y, -0.9, 0, 0, 1, markGhosts ? C_GHOST : C_NOISE);
	for (double x = 1; x <= 11; x += 0.2)
		s.traj.push_back({x, 2.0, 1.3});
	return s;
}

} // namespace scenes
