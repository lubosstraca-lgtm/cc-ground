#pragma once
// Terrain model (DTM) output: regular grid in the output (global) coordinates, contours, TIN,
// writers for DXF (R12), LandXML 1.2 (TIN surface, e.g. OpenSite Designer) and ESRI ASCII grid.
//
// Pure C++17 (no CloudCompare / Qt).

#include "GroundCore.h"

#include <array>
#include <string>
#include <vector>

namespace dtmexport
{

//! local (model) -> output coordinates: global = local * scale + offset (CloudCompare: 1/scale, -shift)
struct Transform
{
	double scale = 1.0;
	double offset[3] = {0, 0, 0};
	std::array<double, 3> toGlobal(double x, double y, double z) const
	{
		return {x * scale + offset[0], y * scale + offset[1], z * scale + offset[2]};
	}
	double toLocal(double g, int axis) const { return (g - offset[axis]) / scale; }
};

//! nodes at round output coordinates: node (i,j) = (x0 + i*step, y0 + j*step), NaN = no data
struct Grid
{
	double x0 = 0, y0 = 0, step = 1;
	int nx = 0, ny = 0;
	std::vector<double> z;
	bool valid(int i, int j) const { return z[size_t(j) * size_t(nx) + size_t(i)] == z[size_t(j) * size_t(nx) + size_t(i)]; }
	double at(int i, int j) const { return z[size_t(j) * size_t(nx) + size_t(i)]; }
	size_t count() const;
};

//! samples the model every `step` metres (output units) where measured terrain (mask 2) is not
//! farther than maxDist; the rest of the model (filled gaps) is left out
Grid sample(const groundcore::Raster& dtm, const Transform& T, double step, double maxDist);

struct Contour
{
	double z = 0;
	bool major = false;
	bool closed = false;
	std::vector<std::array<double, 3>> pts;
};

//! contours every `interval` (round heights), every majorEvery-th one is major; simplified with tol
std::vector<Contour> contours(const Grid& g, double interval, int majorEvery = 5, double simplifyTol = 0.02);

//! TIN of the grid: vertices (valid nodes) and triangles (indices into the vertices)
struct Tin
{
	std::vector<std::array<double, 3>> v;
	std::vector<std::array<uint32_t, 3>> f;
};
Tin triangulate(const Grid& g);

struct DxfOptions
{
	bool spotHeights = true;   //!< layers TEREN_BODY (point) + TEREN_KOTY (height text)
	double spotSpacing = 5.0;  //!< (m) spot heights on a grid of this spacing (multiple of the grid step)
	bool contours = true;      //!< layers VRSTEVNICE / VRSTEVNICE_HLAVNE
	bool tin = false;          //!< layer TEREN_TIN (3DFACE)
	double textHeight = 0.3;
};

bool writeDxf(const std::string& path, const Grid& g, const std::vector<Contour>& cont, const DxfOptions& o, std::string& error);
bool writeLandXml(const std::string& path, const Tin& tin, const std::string& surfaceName, std::string& error);
bool writeAsciiGrid(const std::string& path, const Grid& g, std::string& error);

} // namespace dtmexport
