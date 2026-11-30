// DTM output: grid sampling in global coordinates, contours, TIN, writers.
#include "DtmExport.h"
#include "GroundCore.h"

#include <cmath>
#include <cstdio>
#include <fstream>
#include <random>
#include <sstream>
#include <string>
#include <vector>

int main()
{
	int fails = 0;
	// a cone (hill): z = 10 - 0.5 r around (20, 20), measured on 0..40 except a hole (no data)
	std::vector<float> xyz;
	std::mt19937 rng(3);
	std::normal_distribution<float> N(0.f, 0.003f);
	auto cone = [](double x, double y) { return 10.0 - 0.5 * std::hypot(x - 20, y - 20); };
	for (double x = 0; x <= 40; x += 0.1)
		for (double y = 0; y <= 40; y += 0.1)
		{
			if (std::hypot(x - 32, y - 8) < 4)
				continue; // no data
			xyz.insert(xyz.end(), {float(x) + N(rng), float(y) + N(rng), float(cone(x, y)) + N(rng)});
		}
	const size_t n = xyz.size() / 3;
	std::vector<uint8_t> g(n, 1);
	const groundcore::Raster D = groundcore::modelFromGround(xyz.data(), n, g.data(), 0.25, 1.0);

	// local -> global like a CloudCompare global shift (S-JTSK-like negative coordinates)
	dtmexport::Transform T;
	T.offset[0] = -512345.678;
	T.offset[1] = -1234567.891;
	T.offset[2] = 150.0;
	const dtmexport::Grid G = dtmexport::sample(D, T, 1.0, 0.5);
	printf("grid %d x %d, %zu nodes, x0 %.3f y0 %.3f\n", G.nx, G.ny, G.count(), G.x0, G.y0);
	if (std::fabs(G.x0 - std::round(G.x0)) > 1e-6 || std::fabs(G.y0 - std::round(G.y0)) > 1e-6)
	{
		printf("FAIL: nodes not on round coordinates\n");
		++fails;
	}
	// no node inside the hole, nodes near the hole centre missing
	size_t inHole = 0;
	double worst = 0;
	for (int j = 0; j < G.ny; ++j)
		for (int i = 0; i < G.nx; ++i)
		{
			if (!G.valid(i, j))
				continue;
			const double lx = G.x0 + i - T.offset[0], ly = G.y0 + j - T.offset[1];
			if (std::hypot(lx - 32, ly - 8) < 3)
				++inHole;
			const double e = std::fabs(G.at(i, j) - (cone(lx, ly) + T.offset[2]));
			if (std::hypot(lx - 20, ly - 20) > 1)
				worst = std::max(worst, e);
		}
	printf("nodes in the hole %zu, worst grid error %.3f m\n", inHole, worst);
	if (inHole || worst > 0.08) // the nodes at the rim of the hole are interpolated
		++fails;

	const std::vector<dtmexport::Contour> C = dtmexport::contours(G, 1.0, 5, 0.02);
	size_t closed = 0, major = 0;
	double worstR = 0;
	for (const auto& c : C)
	{
		closed += c.closed;
		major += c.major;
		const double r = (10.0 + 150.0 - c.z) / 0.5;
		for (const auto& p : c.pts)
		{
			const double lx = p[0] - T.offset[0], ly = p[1] - T.offset[1];
			if (std::hypot(lx - 32, ly - 8) < 6)
				continue; // around the hole the contour ends there
			const double e = std::fabs(std::hypot(lx - 20, ly - 20) - r);
			worstR = std::max(worstR, e);
		}
	}
	printf("contours %zu (closed %zu, major %zu), worst radius error %.3f m\n", C.size(), closed, major, worstR);
	// levels 154..159 (r 12 .. 2) are full circles, the larger ones cross the hole or the border
	if (closed < 6 || worstR > 0.08)
		++fails;

	const dtmexport::Tin tin = dtmexport::triangulate(G);
	printf("TIN: %zu vertices, %zu triangles\n", tin.v.size(), tin.f.size());
	if (tin.v.size() != G.count() || tin.f.size() < 2 * (tin.v.size() - 200))
		++fails;

	std::string err;
	dtmexport::DxfOptions o;
	o.tin = true;
	const bool okD = dtmexport::writeDxf("/tmp/cc_ground_test.dxf", G, C, o, err);
	const bool okX = dtmexport::writeLandXml("/tmp/cc_ground_test.xml", tin, "DTM test", err);
	const bool okA = dtmexport::writeAsciiGrid("/tmp/cc_ground_test.asc", G, err);
	if (!okD || !okX || !okA)
	{
		printf("FAIL: write %s\n", err.c_str());
		++fails;
	}
	// the LandXML file has northing first
	std::ifstream x("/tmp/cc_ground_test.xml");
	std::stringstream ss;
	ss << x.rdbuf();
	const std::string s = ss.str();
	const size_t p = s.find("<P id=\"1\">");
	if (p == std::string::npos || s.compare(p + 10, 8, "-1234567") != 0)
	{
		printf("FAIL: LandXML point order (%s)\n", p == std::string::npos ? "none" : s.substr(p, 60).c_str());
		++fails;
	}
	printf(fails ? "FAILED: %d\n" : "all ok\n", fails);
	return fails ? 1 : 0;
}
