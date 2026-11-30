#include "DtmExport.h"

#include <algorithm>
#include <cmath>
#include <ctime>
#include <fstream>
#include <iomanip>
#include <limits>
#include <locale>
#include <sstream>
#include <unordered_map>

namespace dtmexport
{
namespace
{

constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

using P2 = std::array<double, 2>;

void simplify(const std::vector<P2>& in, double tol, std::vector<P2>& out)
{
	out.clear();
	if (in.size() < 3 || tol <= 0)
	{
		out = in;
		return;
	}
	std::vector<char> keep(in.size(), 0);
	keep.front() = keep.back() = 1;
	std::vector<std::pair<size_t, size_t>> st{{0, in.size() - 1}};
	while (!st.empty())
	{
		const auto [a, b] = st.back();
		st.pop_back();
		if (b <= a + 1)
			continue;
		const double dx = in[b][0] - in[a][0], dy = in[b][1] - in[a][1], L = std::hypot(dx, dy);
		double worst = -1;
		size_t wi = a;
		for (size_t i = a + 1; i < b; ++i)
		{
			const double d = L > 1e-12 ? std::fabs(dx * (in[a][1] - in[i][1]) - dy * (in[a][0] - in[i][0])) / L
			                           : std::hypot(in[i][0] - in[a][0], in[i][1] - in[a][1]);
			if (d > worst)
			{
				worst = d;
				wi = i;
			}
		}
		if (worst > tol)
		{
			keep[wi] = 1;
			st.push_back({a, wi});
			st.push_back({wi, b});
		}
	}
	for (size_t i = 0; i < in.size(); ++i)
		if (keep[i])
			out.push_back(in[i]);
}

std::ofstream openOut(const std::string& path)
{
	std::ofstream f(path, std::ios::binary);
	f.imbue(std::locale::classic());
	f << std::fixed;
	return f;
}

} // namespace

size_t Grid::count() const
{
	size_t c = 0;
	for (double v : z)
		c += v == v;
	return c;
}

Grid sample(const groundcore::Raster& D, const Transform& T, double step, double maxDist)
{
	Grid g;
	if (!D.valid() || step <= 0)
		return g;
	// distance (cells) of every model cell from measured terrain
	const size_t cells = size_t(D.nx) * size_t(D.ny);
	std::vector<int> dist(cells, std::numeric_limits<int>::max());
	std::vector<int> q;
	for (size_t c = 0; c < cells; ++c)
		if (D.mask[c] == 2)
		{
			dist[c] = 0;
			q.push_back(int(c));
		}
	for (size_t h = 0; h < q.size(); ++h)
	{
		const int c = q[h], cx = c % D.nx, cy = c / D.nx;
		for (int dy = -1; dy <= 1; ++dy)
			for (int dx = -1; dx <= 1; ++dx)
			{
				const int x = cx + dx, y = cy + dy;
				if (x < 0 || y < 0 || x >= D.nx || y >= D.ny)
					continue;
				const size_t k = size_t(y) * size_t(D.nx) + size_t(x);
				if (dist[k] > dist[size_t(c)] + 1)
				{
					dist[k] = dist[size_t(c)] + 1;
					q.push_back(int(k));
				}
			}
	}
	const double cellOut = D.cell * std::fabs(T.scale);
	const int maxCells = int(std::floor(std::max(0.0, maxDist) / cellOut + 1e-9));
	const auto a = T.toGlobal(D.x0, D.y0, 0), b = T.toGlobal(D.x0 + D.nx * D.cell, D.y0 + D.ny * D.cell, 0);
	const double gx0 = std::ceil(std::min(a[0], b[0]) / step) * step, gy0 = std::ceil(std::min(a[1], b[1]) / step) * step;
	const double gx1 = std::max(a[0], b[0]), gy1 = std::max(a[1], b[1]);
	g.x0 = gx0;
	g.y0 = gy0;
	g.step = step;
	g.nx = std::max(0, int(std::floor((gx1 - gx0) / step)) + 1);
	g.ny = std::max(0, int(std::floor((gy1 - gy0) / step)) + 1);
	if (double(g.nx) * double(g.ny) > 200e6)
	{
		g.nx = g.ny = 0;
		return g;
	}
	g.z.assign(size_t(g.nx) * size_t(g.ny), kNaN);
	for (int j = 0; j < g.ny; ++j)
		for (int i = 0; i < g.nx; ++i)
		{
			const double lx = T.toLocal(g.x0 + i * step, 0), ly = T.toLocal(g.y0 + j * step, 1);
			const int ci = int(std::floor((lx - D.x0) / D.cell)), cj = int(std::floor((ly - D.y0) / D.cell));
			if (ci < 0 || cj < 0 || ci >= D.nx || cj >= D.ny || dist[size_t(cj) * size_t(D.nx) + size_t(ci)] > maxCells)
				continue;
			g.z[size_t(j) * size_t(g.nx) + size_t(i)] = double(D.height(lx, ly)) * T.scale + T.offset[2];
		}
	return g;
}

std::vector<Contour> contours(const Grid& g, double interval, int majorEvery, double simplifyTol)
{
	std::vector<Contour> out;
	if (g.nx < 2 || g.ny < 2 || interval <= 0)
		return out;
	double zmin = std::numeric_limits<double>::max(), zmax = -zmin;
	for (double v : g.z)
		if (v == v)
		{
			zmin = std::min(zmin, v);
			zmax = std::max(zmax, v);
		}
	if (zmin > zmax)
		return out;
	const long k0 = long(std::ceil(zmin / interval)), k1 = long(std::floor(zmax / interval));
	if (k1 - k0 > 5000)
		return out;
	const uint64_t NX = uint64_t(g.nx);
	// edge key: horizontal edge (i,j)-(i+1,j) = 2*(j*nx+i), vertical (i,j)-(i,j+1) = 2*(j*nx+i)+1
	for (long k = k0; k <= k1; ++k)
	{
		const double lev = double(k) * interval;
		const double L = lev + 1e-7; // a node exactly on the level counts as below
		std::unordered_map<uint64_t, P2> pt;
		std::vector<std::pair<uint64_t, uint64_t>> seg;
		auto cross = [&](uint64_t key, int i0, int j0, int i1, int j1) {
			if (pt.count(key))
				return;
			const double za = g.at(i0, j0), zb = g.at(i1, j1);
			const double t = std::min(1.0, std::max(0.0, (L - za) / (zb - za)));
			pt[key] = {g.x0 + (i0 + t * (i1 - i0)) * g.step, g.y0 + (j0 + t * (j1 - j0)) * g.step};
		};
		for (int j = 0; j + 1 < g.ny; ++j)
			for (int i = 0; i + 1 < g.nx; ++i)
			{
				if (!g.valid(i, j) || !g.valid(i + 1, j) || !g.valid(i + 1, j + 1) || !g.valid(i, j + 1))
					continue;
				const double z0 = g.at(i, j), z1 = g.at(i + 1, j), z2 = g.at(i + 1, j + 1), z3 = g.at(i, j + 1);
				const int c = (z0 > L) | ((z1 > L) << 1) | ((z2 > L) << 2) | ((z3 > L) << 3);
				if (c == 0 || c == 15)
					continue;
				const uint64_t eB = 2 * (uint64_t(j) * NX + uint64_t(i));           // bottom (0-1)
				const uint64_t eR = 2 * (uint64_t(j) * NX + uint64_t(i + 1)) + 1;   // right (1-2)
				const uint64_t eT = 2 * (uint64_t(j + 1) * NX + uint64_t(i));       // top (3-2)
				const uint64_t eL = 2 * (uint64_t(j) * NX + uint64_t(i)) + 1;       // left (0-3)
				auto useB = [&]() { cross(eB, i, j, i + 1, j); };
				auto useR = [&]() { cross(eR, i + 1, j, i + 1, j + 1); };
				auto useT = [&]() { cross(eT, i, j + 1, i + 1, j + 1); };
				auto useL = [&]() { cross(eL, i, j, i, j + 1); };
				auto add = [&](uint64_t a, uint64_t b) { seg.push_back({a, b}); };
				switch (c)
				{
				case 1: case 14: useL(); useB(); add(eL, eB); break;
				case 2: case 13: useB(); useR(); add(eB, eR); break;
				case 3: case 12: useL(); useR(); add(eL, eR); break;
				case 4: case 11: useR(); useT(); add(eR, eT); break;
				case 6: case 9: useB(); useT(); add(eB, eT); break;
				case 7: case 8: useL(); useT(); add(eL, eT); break;
				case 5: case 10:
				{
					useL(); useB(); useR(); useT();
					const bool centreHigh = (z0 + z1 + z2 + z3) / 4 > L;
					if ((c == 5) == centreHigh)
					{
						add(eL, eT);
						add(eB, eR);
					}
					else
					{
						add(eL, eB);
						add(eR, eT);
					}
					break;
				}
				default: break;
				}
			}
		// chain the segments through their shared edges
		std::unordered_multimap<uint64_t, size_t> at;
		for (size_t s = 0; s < seg.size(); ++s)
		{
			at.insert({seg[s].first, s});
			at.insert({seg[s].second, s});
		}
		std::vector<char> used(seg.size(), 0);
		auto next = [&](uint64_t key, size_t from) -> long {
			auto r = at.equal_range(key);
			for (auto it = r.first; it != r.second; ++it)
				if (it->second != from && !used[it->second])
					return long(it->second);
			return -1;
		};
		for (size_t s0 = 0; s0 < seg.size(); ++s0)
		{
			if (used[s0])
				continue;
			used[s0] = 1;
			std::vector<uint64_t> keys{seg[s0].first, seg[s0].second};
			// forward
			for (size_t cur = s0;;)
			{
				const long nxt = next(keys.back(), cur);
				if (nxt < 0)
					break;
				used[size_t(nxt)] = 1;
				keys.push_back(seg[size_t(nxt)].first == keys.back() ? seg[size_t(nxt)].second : seg[size_t(nxt)].first);
				cur = size_t(nxt);
			}
			// backward
			std::vector<uint64_t> back;
			for (size_t cur = s0;;)
			{
				const uint64_t endKey = back.empty() ? keys.front() : back.back();
				const long nxt = next(endKey, cur);
				if (nxt < 0)
					break;
				used[size_t(nxt)] = 1;
				back.push_back(seg[size_t(nxt)].first == endKey ? seg[size_t(nxt)].second : seg[size_t(nxt)].first);
				cur = size_t(nxt);
			}
			std::reverse(back.begin(), back.end());
			back.insert(back.end(), keys.begin(), keys.end());
			std::vector<P2> line;
			for (uint64_t key : back)
				line.push_back(pt[key]);
			Contour C;
			C.z = lev;
			C.major = majorEvery > 0 && (k % majorEvery) == 0;
			C.closed = back.size() > 3 && back.front() == back.back();
			if (C.closed)
				line.pop_back();
			std::vector<P2> s;
			simplify(line, simplifyTol, s);
			if (s.size() < 2)
				continue;
			for (const P2& p : s)
				C.pts.push_back({p[0], p[1], lev});
			out.push_back(std::move(C));
		}
	}
	return out;
}

Tin triangulate(const Grid& g)
{
	Tin t;
	std::vector<uint32_t> id(g.z.size(), UINT32_MAX);
	for (int j = 0; j < g.ny; ++j)
		for (int i = 0; i < g.nx; ++i)
			if (g.valid(i, j))
			{
				id[size_t(j) * size_t(g.nx) + size_t(i)] = uint32_t(t.v.size());
				t.v.push_back({g.x0 + i * g.step, g.y0 + j * g.step, g.at(i, j)});
			}
	for (int j = 0; j + 1 < g.ny; ++j)
		for (int i = 0; i + 1 < g.nx; ++i)
		{
			const uint32_t a = id[size_t(j) * size_t(g.nx) + size_t(i)], b = id[size_t(j) * size_t(g.nx) + size_t(i + 1)],
			               c = id[size_t(j + 1) * size_t(g.nx) + size_t(i + 1)], d = id[size_t(j + 1) * size_t(g.nx) + size_t(i)];
			const int nv = (a != UINT32_MAX) + (b != UINT32_MAX) + (c != UINT32_MAX) + (d != UINT32_MAX);
			if (nv == 4)
			{
				// the shorter diagonal in 3D follows breaklines better
				if (std::fabs(t.v[a][2] - t.v[c][2]) <= std::fabs(t.v[b][2] - t.v[d][2]))
				{
					t.f.push_back({a, b, c});
					t.f.push_back({a, c, d});
				}
				else
				{
					t.f.push_back({a, b, d});
					t.f.push_back({b, c, d});
				}
			}
			else if (nv == 3)
			{
				std::array<uint32_t, 3> f{};
				int k = 0;
				for (uint32_t v : {a, b, c, d})
					if (v != UINT32_MAX)
						f[size_t(k++)] = v;
				t.f.push_back(f);
			}
		}
	return t;
}

bool writeDxf(const std::string& path, const Grid& g, const std::vector<Contour>& cont, const DxfOptions& o, std::string& error)
{
	std::ofstream f = openOut(path);
	if (!f)
	{
		error = "Cannot write " + path;
		return false;
	}
	std::ostringstream e;
	e.imbue(std::locale::classic());
	e << std::fixed;
	auto G = [&](std::ostream& s, int c, const std::string& v) { s << c << "\n" << v << "\n"; };
	auto GD = [&](std::ostream& s, int c, double v) { s << c << "\n" << std::setprecision(4) << v << "\n"; };
	double mn[3] = {1e300, 1e300, 1e300}, mx[3] = {-1e300, -1e300, -1e300};
	auto ext = [&](double x, double y, double z) {
		mn[0] = std::min(mn[0], x), mn[1] = std::min(mn[1], y), mn[2] = std::min(mn[2], z);
		mx[0] = std::max(mx[0], x), mx[1] = std::max(mx[1], y), mx[2] = std::max(mx[2], z);
	};
	// ---- entities
	if (o.contours)
		for (const Contour& c : cont)
		{
			G(e, 0, "POLYLINE");
			G(e, 8, c.major ? "VRSTEVNICE_HLAVNE" : "VRSTEVNICE");
			G(e, 66, "1");
			GD(e, 10, 0);
			GD(e, 20, 0);
			GD(e, 30, 0);
			G(e, 70, c.closed ? "9" : "8");
			for (const auto& p : c.pts)
			{
				G(e, 0, "VERTEX");
				G(e, 8, c.major ? "VRSTEVNICE_HLAVNE" : "VRSTEVNICE");
				GD(e, 10, p[0]);
				GD(e, 20, p[1]);
				GD(e, 30, p[2]);
				G(e, 70, "32");
				ext(p[0], p[1], p[2]);
			}
			G(e, 0, "SEQEND");
			G(e, 8, c.major ? "VRSTEVNICE_HLAVNE" : "VRSTEVNICE");
		}
	if (o.spotHeights && o.spotSpacing > 0 && g.nx > 0)
	{
		const int every = std::max(1, int(std::round(o.spotSpacing / g.step)));
		for (int j = 0; j < g.ny; ++j)
			for (int i = 0; i < g.nx; ++i)
			{
				const double x = g.x0 + i * g.step, y = g.y0 + j * g.step;
				// on round coordinates of the spacing
				if (std::fabs(std::remainder(x, every * g.step)) > 1e-6 || std::fabs(std::remainder(y, every * g.step)) > 1e-6 || !g.valid(i, j))
					continue;
				const double z = g.at(i, j);
				G(e, 0, "POINT");
				G(e, 8, "TEREN_BODY");
				GD(e, 10, x);
				GD(e, 20, y);
				GD(e, 30, z);
				std::ostringstream t;
				t.imbue(std::locale::classic());
				t << std::fixed << std::setprecision(2) << z;
				G(e, 0, "TEXT");
				G(e, 8, "TEREN_KOTY");
				GD(e, 10, x + 0.15);
				GD(e, 20, y + 0.15);
				GD(e, 30, z);
				GD(e, 40, o.textHeight);
				G(e, 1, t.str());
				ext(x, y, z);
			}
	}
	if (o.tin)
	{
		const Tin t = triangulate(g);
		for (const auto& tri : t.f)
		{
			G(e, 0, "3DFACE");
			G(e, 8, "TEREN_TIN");
			for (int k = 0; k < 4; ++k)
			{
				const auto& p = t.v[tri[size_t(std::min(k, 2))]];
				GD(e, 10 + k, p[0]);
				GD(e, 20 + k, p[1]);
				GD(e, 30 + k, p[2]);
				ext(p[0], p[1], p[2]);
			}
		}
	}
	// ---- header + tables
	const bool hasExt = mn[0] <= mx[0];
	std::ostringstream h;
	h.imbue(std::locale::classic());
	h << std::fixed;
	G(h, 0, "SECTION");
	G(h, 2, "HEADER");
	G(h, 9, "$ACADVER");
	G(h, 1, "AC1009");
	G(h, 9, "$EXTMIN");
	GD(h, 10, hasExt ? mn[0] : 0);
	GD(h, 20, hasExt ? mn[1] : 0);
	GD(h, 30, hasExt ? mn[2] : 0);
	G(h, 9, "$EXTMAX");
	GD(h, 10, hasExt ? mx[0] : 0);
	GD(h, 20, hasExt ? mx[1] : 0);
	GD(h, 30, hasExt ? mx[2] : 0);
	G(h, 0, "ENDSEC");
	struct Layer
	{
		const char* name;
		int color;
	};
	const Layer layers[] = {{"0", 7}, {"VRSTEVNICE", 9}, {"VRSTEVNICE_HLAVNE", 32}, {"TEREN_BODY", 7}, {"TEREN_KOTY", 8}, {"TEREN_TIN", 252}};
	G(h, 0, "SECTION");
	G(h, 2, "TABLES");
	G(h, 0, "TABLE");
	G(h, 2, "LTYPE");
	G(h, 70, "1");
	G(h, 0, "LTYPE");
	G(h, 2, "CONTINUOUS");
	G(h, 70, "64");
	G(h, 3, "Solid line");
	G(h, 72, "65");
	G(h, 73, "0");
	GD(h, 40, 0);
	G(h, 0, "ENDTAB");
	G(h, 0, "TABLE");
	G(h, 2, "LAYER");
	G(h, 70, std::to_string(sizeof(layers) / sizeof(layers[0])));
	for (const Layer& L : layers)
	{
		G(h, 0, "LAYER");
		G(h, 2, L.name);
		G(h, 70, "0");
		G(h, 62, std::to_string(L.color));
		G(h, 6, "CONTINUOUS");
	}
	G(h, 0, "ENDTAB");
	G(h, 0, "TABLE");
	G(h, 2, "STYLE");
	G(h, 70, "1");
	G(h, 0, "STYLE");
	G(h, 2, "STANDARD");
	G(h, 70, "0");
	GD(h, 40, 0);
	GD(h, 41, 1);
	GD(h, 50, 0);
	G(h, 71, "0");
	GD(h, 42, 0.2);
	G(h, 3, "txt");
	G(h, 4, "");
	G(h, 0, "ENDTAB");
	G(h, 0, "ENDSEC");
	G(h, 0, "SECTION");
	G(h, 2, "ENTITIES");
	f << h.str() << e.str() << "0\nENDSEC\n0\nEOF\n";
	if (!f)
	{
		error = "Write error: " + path;
		return false;
	}
	return true;
}

bool writeLandXml(const std::string& path, const Tin& tin, const std::string& surfaceName, std::string& error)
{
	std::ofstream f = openOut(path);
	if (!f)
	{
		error = "Cannot write " + path;
		return false;
	}
	const std::time_t now = std::time(nullptr);
	std::tm tm{};
#ifdef _WIN32
	localtime_s(&tm, &now);
#else
	localtime_r(&now, &tm);
#endif
	char date[16], time[16];
	std::strftime(date, sizeof(date), "%Y-%m-%d", &tm);
	std::strftime(time, sizeof(time), "%H:%M:%S", &tm);
	std::string name;
	for (char c : surfaceName)
		name += (c == '<' || c == '>' || c == '&' || c == '"') ? '_' : c;
	f << "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n"
	  << "<LandXML xmlns=\"http://www.landxml.org/schema/LandXML-1.2\" version=\"1.2\" date=\"" << date << "\" time=\"" << time << "\">\n"
	  << "  <Units>\n"
	  << "    <Metric areaUnit=\"squareMeter\" linearUnit=\"meter\" volumeUnit=\"cubicMeter\" temperatureUnit=\"celsius\" pressureUnit=\"milliBars\""
	     " diameterUnit=\"millimeter\" angularUnit=\"decimal degrees\" directionUnit=\"decimal degrees\"/>\n"
	  << "  </Units>\n"
	  << "  <Application name=\"qSlamGround\" manufacturer=\"cc-ground\" version=\"1\"/>\n"
	  << "  <Surfaces>\n"
	  << "    <Surface name=\"" << name << "\">\n"
	  << "      <Definition surfType=\"TIN\">\n"
	  << "        <Pnts>\n";
	// LandXML points are "northing easting elevation"
	for (size_t i = 0; i < tin.v.size(); ++i)
		f << "          <P id=\"" << i + 1 << "\">" << std::setprecision(4) << tin.v[i][1] << " " << tin.v[i][0] << " " << tin.v[i][2] << "</P>\n";
	f << "        </Pnts>\n"
	  << "        <Faces>\n";
	for (const auto& t : tin.f)
		f << "          <F>" << t[0] + 1 << " " << t[1] + 1 << " " << t[2] + 1 << "</F>\n";
	f << "        </Faces>\n"
	  << "      </Definition>\n"
	  << "    </Surface>\n"
	  << "  </Surfaces>\n"
	  << "</LandXML>\n";
	if (!f)
	{
		error = "Write error: " + path;
		return false;
	}
	return true;
}

bool writeAsciiGrid(const std::string& path, const Grid& g, std::string& error)
{
	std::ofstream f = openOut(path);
	if (!f)
	{
		error = "Cannot write " + path;
		return false;
	}
	f << "ncols " << g.nx << "\nnrows " << g.ny << "\n"
	  << std::setprecision(4) << "xllcenter " << g.x0 << "\nyllcenter " << g.y0 << "\ncellsize " << g.step << "\nNODATA_value -9999\n";
	f << std::setprecision(3);
	for (int j = g.ny - 1; j >= 0; --j)
	{
		for (int i = 0; i < g.nx; ++i)
		{
			if (i)
				f << ' ';
			if (g.valid(i, j))
				f << g.at(i, j);
			else
				f << "-9999";
		}
		f << '\n';
	}
	if (!f)
	{
		error = "Write error: " + path;
		return false;
	}
	return true;
}

} // namespace dtmexport
