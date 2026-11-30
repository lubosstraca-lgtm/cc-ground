#include "qSlamGround.h"
#include "CCCompat.h"
#include "DtmExport.h"
#include "GroundCore.h"
#include "GroundDialog.h"

// CloudCompare
#include <FileIOFilter.h>
#include <ccCommandLineInterface.h>
#include <ccHObjectCaster.h>
#include <ccMesh.h>
#include <ccPointCloud.h>
#include <ccScalarField.h>

// Qt
#include <QAction>
#include <QApplication>
#include <QDateTime>
#include <QElapsedTimer>
#include <QFileInfo>
#include <QMainWindow>
#include <QMutex>
#include <QMutexLocker>
#include <QProgressDialog>
#include <QRegularExpression>
#include <QThread>

// std
#include <algorithm>
#include <atomic>
#include <cmath>
#include <functional>
#include <set>
#include <string>
#include <thread>
#include <type_traits>
#include <vector>

static_assert(std::is_same<PointCoordinateType, float>::value, "qSlamGround expects float point coordinates");
static_assert(sizeof(CCVector3) == 3 * sizeof(float), "qSlamGround expects packed CCVector3");

namespace
{

const char* kClassField = "Classification";
const char* kHagField = "HeightAboveGround";
const char* kVersion = "1.0";

QString tag()
{
	return QStringLiteral("[SLAM Ground] ");
}

//! console / command line output: level 0 info, 1 warning, 2 error
using Log = std::function<void(const QString&, int)>;

//! runs the job in a worker thread with a progress dialog (parent == nullptr: directly, no dialog)
bool runWithProgress(QWidget* parent, const QString& title, const std::function<void(const groundcore::Progress&)>& job, QString& error)
{
	if (!parent)
	{
		try
		{
			job({});
		}
		catch (const std::bad_alloc&)
		{
			error = "Nedostatok pamäte";
			return false;
		}
		catch (const std::exception& e)
		{
			error = QString("Chyba: ") + e.what();
			return false;
		}
		return true;
	}
	QProgressDialog pdlg(title, "Zrušiť", 0, 100, parent);
	pdlg.setWindowTitle("SLAM terén");
	pdlg.setWindowModality(Qt::WindowModal);
	pdlg.setMinimumDuration(0);
	pdlg.setValue(0);

	std::atomic<int> pct{0};
	std::atomic<bool> cancel{false}, done{false};
	QMutex mtx;
	std::string stage;
	std::string err;
	groundcore::Progress progress = [&](const char* s, double f) {
		pct = int(f * 100.0);
		{
			QMutexLocker lk(&mtx);
			stage = s;
		}
		return !cancel.load();
	};
	std::thread worker([&]() {
		try
		{
			job(progress);
		}
		catch (const std::bad_alloc&)
		{
			err = "Nedostatok pamäte";
		}
		catch (const std::exception& e)
		{
			err = std::string("Chyba: ") + e.what();
		}
		catch (...)
		{
			err = "Neznáma chyba";
		}
		done = true;
	});
	while (!done)
	{
		{
			QMutexLocker lk(&mtx);
			pdlg.setLabelText(QString("%1\n%2").arg(title, QString::fromStdString(stage)));
		}
		pdlg.setValue(std::min(99, pct.load()));
		QApplication::processEvents(QEventLoop::AllEvents, 50);
		if (pdlg.wasCanceled())
			cancel = true;
		QThread::msleep(30);
	}
	worker.join();
	pdlg.close();
	error = QString::fromStdString(err);
	return !cancel.load() && err.empty();
}

std::vector<ccPointCloud*> selectedClouds(ccMainAppInterface* app)
{
	std::vector<ccPointCloud*> clouds;
	for (ccHObject* e : app->getSelectedEntities())
		if (e && e->isA(CC_TYPES::POINT_CLOUD))
			clouds.push_back(ccHObjectCaster::ToPointCloud(e));
	return clouds;
}

//! local -> global (output) coordinates of a cloud: global = local / scale - shift
dtmexport::Transform transformOf(ccPointCloud* pc)
{
	dtmexport::Transform T;
	const double s = pc->getGlobalScale();
	const CCVector3d shift = pc->getGlobalShift();
	T.scale = s != 0 ? 1.0 / s : 1.0;
	T.offset[0] = -shift.x;
	T.offset[1] = -shift.y;
	T.offset[2] = -shift.z;
	return T;
}

//! file name for one of several clouds
QString perCloud(const QString& base, ccPointCloud* pc, size_t count)
{
	if (count <= 1)
		return base;
	QString name = pc->getName();
	name.replace(QRegularExpression("[\\\\/:*?\"<>|\\s]+"), "_");
	return base + "_" + name;
}

//! points left out: their class (field Classification) is one of `classes`
std::vector<uint8_t> exclusionMask(ccPointCloud* pc, const std::set<int>& classes, size_t& count)
{
	count = 0;
	std::vector<uint8_t> m;
	CCCoreLib::ScalarField* sf = cccompat::sfByName(pc, kClassField);
	if (!sf || classes.empty())
		return m;
	m.assign(pc->size(), 0);
	for (unsigned i = 0; i < pc->size(); ++i)
	{
		const ScalarType v = sf->getValue(i);
		if (std::isfinite(v) && classes.count(int(std::lround(v))))
		{
			m[i] = 1;
			++count;
		}
	}
	if (!count)
		m.clear();
	return m;
}

struct ClassStats
{
	size_t ground = 0, newGround = 0, demoted = 0, protectedPts = 0, excluded = 0;
	bool created = false;
};

//! ASPRS classification in the field Classification (exported to LAS / LAZ as the point class):
//! terrain -> 2, a point that had 2 and is no terrain -> 1; classes 6 and up (buildings, noise, water,
//! ...) and excluded points are kept. A missing field is created (other points 1).
ClassStats writeClassification(ccPointCloud* pc, const std::vector<uint8_t>& ground, const std::vector<uint8_t>& excl)
{
	ClassStats st;
	const size_t n = pc->size();
	CCCoreLib::ScalarField* sf = cccompat::sfByName(pc, kClassField);
	if (!sf)
	{
		st.created = true;
		cccompat::setScalarFieldFn(pc, kClassField, n, [&](size_t i) {
			st.ground += ground[i];
			st.newGround += ground[i];
			return ground[i] ? 2.f : 1.f;
		});
		return st;
	}
	for (size_t i = 0; i < n; ++i)
	{
		if (!excl.empty() && excl[i])
		{
			++st.excluded;
			continue;
		}
		const ScalarType v = sf->getValue(unsigned(i));
		const long c = std::isfinite(v) ? std::lround(v) : 1;
		if (c >= 6)
		{
			++st.protectedPts;
			continue;
		}
		if (ground[i])
		{
			++st.ground;
			if (c != 2)
			{
				++st.newGround;
				sf->setValue(unsigned(i), ScalarType(2));
			}
		}
		else if (c == 2)
		{
			++st.demoted;
			sf->setValue(unsigned(i), ScalarType(1));
		}
		else if (!std::isfinite(v))
			sf->setValue(unsigned(i), ScalarType(1));
	}
	sf->computeMinAndMax();
	return st;
}

//! save a cloud without dialogs (format from the extension; LAS / LAZ export the field Classification)
bool saveCloudFile(ccPointCloud* pc, const QString& outFile, QWidget* parent, const Log& log)
{
	FileIOFilter::SaveParameters sp;
	sp.alwaysDisplaySaveDialog = false;
	sp.parentWidget = parent;
	const QString ext = QFileInfo(outFile).suffix().toLower();
	FileIOFilter::Shared filter = FileIOFilter::FindBestFilterForExtension(ext);
	const CC_FILE_ERROR se = filter ? FileIOFilter::SaveToFile(pc, outFile, sp, filter) : CC_FERR_UNKNOWN_FILE;
	if (se == CC_FERR_NO_ERROR)
		log("Mračno uložené: " + outFile, 0);
	else
		log("Mračno sa nepodarilo uložiť: " + outFile + (filter ? QString() : QString(" (formát nie je dostupný)")), 2);
	return se == CC_FERR_NO_ERROR;
}

//! terrain model outputs: mesh under the cloud, DXF / LandXML / ASCII grid files
void modelOutputs(ccMainAppInterface* app, ccPointCloud* pc, const groundcore::Raster& D, const DtmOutput& o, const QString& base, const Log& log)
{
	if (!o.mesh && !o.files)
		return;
	const dtmexport::Transform T = transformOf(pc);
	const dtmexport::Grid G = dtmexport::sample(D, T, o.step, o.maxDist);
	if (G.count() < 3)
	{
		log("Model terénu: žiadne body (skontroluj krok mriežky a max. vzdialenosť)", 1);
		return;
	}
	log(QString("Model terénu: mriežka %1 m, %2 bodov").arg(o.step).arg(G.count()), 0);
	const dtmexport::Tin tin = dtmexport::triangulate(G);
	if (o.files && !base.isEmpty())
	{
		std::string err;
		if (o.dxf)
		{
			std::vector<dtmexport::Contour> C;
			if (o.contour > 0)
				C = dtmexport::contours(G, o.contour, o.majorEvery, 0.02);
			dtmexport::DxfOptions d;
			d.contours = o.contour > 0;
			d.spotHeights = o.spots;
			d.spotSpacing = o.spotSpacing;
			d.tin = o.tin;
			const QString f = base + ".dxf";
			if (dtmexport::writeDxf(f.toStdString(), G, C, d, err))
				log(QString("DXF: %1 (%2 vrstevníc)").arg(f).arg(C.size()), 0);
			else
				log("DXF sa nepodarilo uložiť: " + QString::fromStdString(err), 2);
		}
		if (o.xml)
		{
			const QString f = base + ".xml";
			if (dtmexport::writeLandXml(f.toStdString(), tin, ("DTM " + pc->getName()).toStdString(), err))
				log(QString("LandXML: %1 (%2 trojuholníkov)").arg(f).arg(tin.f.size()), 0);
			else
				log("LandXML sa nepodarilo uložiť: " + QString::fromStdString(err), 2);
		}
		if (o.asc)
		{
			const QString f = base + ".asc";
			if (dtmexport::writeAsciiGrid(f.toStdString(), G, err))
				log("ASCII grid: " + f, 0);
			else
				log("ASCII grid sa nepodarilo uložiť: " + QString::fromStdString(err), 2);
		}
	}
	if (o.mesh && !tin.f.empty())
	{
		auto* vert = new ccPointCloud("vertices");
		auto* mesh = new ccMesh(vert);
		if (!vert->reserve(unsigned(tin.v.size())) || !mesh->reserve(tin.f.size()))
		{
			delete mesh;
			delete vert;
			log("Mesh terénu: nedostatok pamäte", 2);
			return;
		}
		for (const auto& v : tin.v)
			vert->addPoint(CCVector3(PointCoordinateType(T.toLocal(v[0], 0)), PointCoordinateType(T.toLocal(v[1], 1)),
			                         PointCoordinateType(T.toLocal(v[2], 2))));
		for (const auto& f : tin.f)
			mesh->addTriangle(f[0], f[1], f[2]);
		vert->copyGlobalShiftAndScale(*pc);
		const int hIdx = cccompat::setScalarFieldFn(vert, "Height", tin.v.size(), [&tin](size_t i) { return float(tin.v[i][2]); });
		if (hIdx >= 0)
			vert->setCurrentDisplayedScalarField(hIdx);
		vert->setEnabled(false);
		mesh->addChild(vert);
		mesh->setName("DTM - " + pc->getName());
		mesh->computeNormals(true);
		mesh->showNormals(true);
		mesh->showSF(hIdx >= 0);
		if (app)
		{
			pc->addChild(mesh);
			app->addToDB(mesh);
		}
		else
			delete mesh;
		log(QString("Mesh terénu: %1 trojuholníkov").arg(tin.f.size()), 0);
	}
}

//! classification of one cloud with the settings; dtm: the terrain model (for the outputs)
bool classifyCloud(ccMainAppInterface* app, QWidget* parent, ccPointCloud* pc, const GroundSettings& s, const Log& log, groundcore::Raster& dtm)
{
	const size_t n = pc->size();
	if (n == 0)
		return false;
	groundcore::Params p = s.p;

	// points left out (noise classes)
	size_t nExcl = 0;
	std::vector<uint8_t> excl;
	if (s.excludeNoise)
	{
		excl = exclusionMask(pc, s.noiseClasses, nExcl);
		if (nExcl)
			log(QString("Vynechané body (šum, triedy %1): %2").arg([&]() {
				QStringList l;
				for (int c : s.noiseClasses)
					l << QString::number(c);
				return l.join(", ");
			}())
			        .arg(nExcl),
			    0);
	}
	p.exclude = excl.empty() ? nullptr : excl.data();

	// trajectory in the local coordinates of this cloud (a position every ~0.2 m is enough)
	std::vector<std::array<double, 3>> traj;
	if (s.trajectory && s.trajectory != pc)
	{
		ccPointCloud* t = s.trajectory;
		CCVector3d last(1e300, 1e300, 1e300);
		for (unsigned i = 0; i < t->size(); ++i)
		{
			const CCVector3d G = t->toGlobal3d<PointCoordinateType>(*t->getPoint(i));
			if ((G - last).norm() < 0.2)
				continue;
			last = G;
			const CCVector3d L = pc->toLocal3d<double>(G);
			traj.push_back({L.x, L.y, L.z});
		}
		p.trajectory = &traj;
		log(QString("Trajektória '%1': %2 polôh").arg(t->getName()).arg(traj.size()), 0);
	}

	// external terrain in the local coordinates of this cloud (the clouds may have different shifts)
	std::vector<float> ext;
	groundcore::External ge;
	if (s.external && s.external != pc)
	{
		ccPointCloud* e = s.external;
		CCCoreLib::ScalarField* cls = s.extField.isEmpty() ? nullptr : cccompat::sfByName(e, s.extField.toStdString());
		if (!s.extField.isEmpty() && !cls)
			log(QString("Mračno '%1' nemá pole '%2' – použijú sa všetky body").arg(e->getName(), s.extField), 1);
		ccBBox bb = pc->getOwnBB();
		const double m = 10.0;
		for (unsigned i = 0; i < e->size(); ++i)
		{
			if (cls && std::lround(cls->getValue(i)) != s.extClass)
				continue;
			const CCVector3 P = pc->toLocal3pc<double>(e->toGlobal3d<PointCoordinateType>(*e->getPoint(i)));
			if (P.x < bb.minCorner().x - m || P.x > bb.maxCorner().x + m || P.y < bb.minCorner().y - m || P.y > bb.maxCorner().y + m)
				continue;
			ext.insert(ext.end(), {P.x, P.y, P.z});
		}
		log(QString("Externý terén '%1': %2 bodov v oblasti").arg(e->getName()).arg(ext.size() / 3), 0);
		if (ext.empty())
			log("V oblasti mračna nie sú žiadne body externého terénu (skontroluj súradnice / triedu)", 1);
		ge.xyz = ext.empty() ? nullptr : ext.data();
		ge.n = ext.size() / 3;
		ge.alignHeight = s.extAlign;
		ge.replace = s.extReplace;
	}

	const float* xyz = reinterpret_cast<const float*>(pc->getPoint(0));
	groundcore::NormalZ nz;
	if (pc->hasNormals() && p.useNormals)
		nz = [pc](size_t i) { return float(pc->getPointNormal(unsigned(i)).z); };
	else
		p.useNormals = false;
	groundcore::Result R;
	QElapsedTimer timer;
	timer.start();
	QString error;
	const bool ok = runWithProgress(parent, QString("Klasifikácia terénu '%1' (%2 mil. bodov)").arg(pc->getName()).arg(double(n) / 1e6, 0, 'f', 1),
	                                [&](const groundcore::Progress& progress) { R = groundcore::classify(xyz, n, nz, p, ge.n ? &ge : nullptr, progress); },
	                                error);
	if (!ok || !R.ok)
	{
		const QString msg = R.cancelled ? QString("Prerušené.")
		                                : (!error.isEmpty() ? error
		                                                    : (R.error == "no terrain found" ? QString("Nenašiel sa žiadny terén.") : QString::fromStdString(R.error)));
		log(QString("'%1': %2").arg(pc->getName(), msg), 2);
		return false;
	}
	for (const QString& line : QString::fromStdString(R.log).split('\n', Qt::SkipEmptyParts))
		log(line, line.startsWith("WARNING") ? 1 : 0);

	// ---- fields
	const ClassStats cs = writeClassification(pc, R.ground, excl);
	if (s.writeHag)
		cccompat::setScalarFieldFn(pc, kHagField, n, [&R](size_t i) { return R.hag[i]; });
	if (s.writeSnGround)
		cccompat::setScalarFieldFn(pc, "SN Ground", n, [&R](size_t i) { return float(R.ground[i]); });
	const int cIdx = pc->getScalarFieldIndexByName(kClassField);
	if (cIdx >= 0)
	{
		pc->setCurrentDisplayedScalarField(cIdx);
		pc->showSF(true);
	}
	// what was done, for the next tools (saved with BIN files)
	pc->setMetaData("SlamGround.Version", QString(kVersion));
	pc->setMetaData("SlamGround.Date", QDateTime::currentDateTime().toString(Qt::ISODate));
	pc->setMetaData("SlamGround.Preset", s.preset);
	pc->setMetaData("SlamGround.Params",
	                QString("cell=%1 window=%2 maxStep=%3 maxDrop=%4 tolerance=%5 below=%6 maxSlope=%7 minLevelArea=%8 normals=%9 refine=%10 coarse=%11")
	                    .arg(p.cell)
	                    .arg(p.window)
	                    .arg(p.maxStep)
	                    .arg(p.maxDrop)
	                    .arg(p.tolerance)
	                    .arg(p.below)
	                    .arg(p.maxSlopeDeg)
	                    .arg(p.minLevelArea)
	                    .arg(p.useNormals ? 1 : 0)
	                    .arg(p.refineIterations)
	                    .arg(p.coarseWindow));
	pc->prepareDisplayForRefresh();

	log(QString("'%1': terén %2 z %3 bodov (%4 %), %5 s%6")
	        .arg(pc->getName())
	        .arg(R.groundCount)
	        .arg(n)
	        .arg(100.0 * double(R.groundCount) / double(std::max<size_t>(1, n)), 0, 'f', 1)
	        .arg(double(timer.elapsed()) / 1000.0, 0, 'f', 1)
	        .arg(R.externalUsed ? QString(", externý terén posunutý o %1 m").arg(R.externalOffset, 0, 'f', 3) : QString()),
	    0);
	log(QString("Classification: trieda 2 %1 bodov (nových %2), z 2 na 1: %3, nezmenené triedy 6+: %4, vynechané: %5%6")
	        .arg(cs.ground)
	        .arg(cs.newGround)
	        .arg(cs.demoted)
	        .arg(cs.protectedPts)
	        .arg(cs.excluded)
	        .arg(cs.created ? QString(" (pole vytvorené)") : QString()),
	    0);
	dtm = std::move(R.dtm);
	(void)app;
	return true;
}

// ------------------------------------------------------------------ command line
struct CommandSlamGround : public ccCommandLineInterface::Command
{
	CommandSlamGround()
	    : ccCommandLineInterface::Command("SLAM ground", "SLAM_GROUND")
	{
	}

	bool process(ccCommandLineInterface& cmd) override
	{
		cmd.print("[SLAM Ground]");
		if (cmd.clouds().empty())
			return cmd.error("No cloud loaded");
		GroundSettings s;
		const QStringList presets = GroundDialog::presetNames();
		s.preset = presets.front();
		GroundDialog::presetParams(s.preset, s.p);
		QStringList formats{"dxf", "xml"};
		while (!cmd.arguments().empty())
		{
			const QString arg = cmd.arguments().front();
			auto takeNum = [&](double& v) {
				cmd.arguments().pop_front();
				bool ok = false;
				if (!cmd.arguments().empty())
					v = cmd.arguments().takeFirst().toDouble(&ok);
				return ok;
			};
			auto takeStr = [&](QString& v) {
				cmd.arguments().pop_front();
				if (cmd.arguments().empty())
					return false;
				v = cmd.arguments().takeFirst();
				return true;
			};
			double tmp = 0;
			QString str;
			if (ccCommandLineInterface::IsCommand(arg, "PRESET"))
			{
				if (!takeStr(str))
					return cmd.error("Missing -PRESET value (EXTERIOR, INTERIOR, FOREST)");
				const QString u = str.toUpper();
				const int k = u == "EXTERIOR" ? 0 : u == "INTERIOR" ? 1 : u == "FOREST" ? 2 : -1;
				if (k < 0 || k >= presets.size())
					return cmd.error("Unknown -PRESET " + str);
				s.preset = presets[k];
				GroundDialog::presetParams(s.preset, s.p);
			}
			else if (ccCommandLineInterface::IsCommand(arg, "CELL"))
			{
				if (!takeNum(s.p.cell))
					return cmd.error("Invalid -CELL value");
			}
			else if (ccCommandLineInterface::IsCommand(arg, "WINDOW"))
			{
				if (!takeNum(s.p.window))
					return cmd.error("Invalid -WINDOW value");
			}
			else if (ccCommandLineInterface::IsCommand(arg, "MAX_STEP"))
			{
				if (!takeNum(s.p.maxStep))
					return cmd.error("Invalid -MAX_STEP value");
			}
			else if (ccCommandLineInterface::IsCommand(arg, "MAX_DROP"))
			{
				if (!takeNum(s.p.maxDrop))
					return cmd.error("Invalid -MAX_DROP value");
			}
			else if (ccCommandLineInterface::IsCommand(arg, "TOLERANCE"))
			{
				if (!takeNum(s.p.tolerance))
					return cmd.error("Invalid -TOLERANCE value");
			}
			else if (ccCommandLineInterface::IsCommand(arg, "BELOW"))
			{
				if (!takeNum(s.p.below))
					return cmd.error("Invalid -BELOW value");
			}
			else if (ccCommandLineInterface::IsCommand(arg, "MAX_SLOPE"))
			{
				if (!takeNum(s.p.maxSlopeDeg))
					return cmd.error("Invalid -MAX_SLOPE value");
			}
			else if (ccCommandLineInterface::IsCommand(arg, "MIN_LEVEL_AREA"))
			{
				if (!takeNum(s.p.minLevelArea))
					return cmd.error("Invalid -MIN_LEVEL_AREA value");
			}
			else if (ccCommandLineInterface::IsCommand(arg, "COARSE_WINDOW"))
			{
				if (!takeNum(s.p.coarseWindow))
					return cmd.error("Invalid -COARSE_WINDOW value");
			}
			else if (ccCommandLineInterface::IsCommand(arg, "NO_NORMALS"))
			{
				cmd.arguments().pop_front();
				s.p.useNormals = false;
			}
			else if (ccCommandLineInterface::IsCommand(arg, "NO_REFINE"))
			{
				cmd.arguments().pop_front();
				s.p.refineIterations = 0;
			}
			else if (ccCommandLineInterface::IsCommand(arg, "KEEP_NOISE"))
			{
				cmd.arguments().pop_front();
				s.excludeNoise = false;
			}
			else if (ccCommandLineInterface::IsCommand(arg, "NOISE_CLASSES"))
			{
				if (!takeStr(str))
					return cmd.error("Missing -NOISE_CLASSES value (e.g. 7,18)");
				s.noiseClasses.clear();
				for (const QString& t : str.split(QRegularExpression("[,;\\s]+"), Qt::SkipEmptyParts))
					s.noiseClasses.insert(t.toInt());
			}
			else if (ccCommandLineInterface::IsCommand(arg, "NO_HAG"))
			{
				cmd.arguments().pop_front();
				s.writeHag = false;
			}
			else if (ccCommandLineInterface::IsCommand(arg, "SN_GROUND"))
			{
				cmd.arguments().pop_front();
				s.writeSnGround = true;
			}
			else if (ccCommandLineInterface::IsCommand(arg, "DTM"))
			{
				if (!takeStr(s.dtm.base))
					return cmd.error("Missing -DTM file name (without extension)");
				s.dtm.files = true;
			}
			else if (ccCommandLineInterface::IsCommand(arg, "DTM_FORMATS"))
			{
				if (!takeStr(str))
					return cmd.error("Missing -DTM_FORMATS value (e.g. dxf,xml,asc)");
				formats = str.toLower().split(QRegularExpression("[,;\\s]+"), Qt::SkipEmptyParts);
			}
			else if (ccCommandLineInterface::IsCommand(arg, "DTM_STEP"))
			{
				if (!takeNum(s.dtm.step))
					return cmd.error("Invalid -DTM_STEP value");
			}
			else if (ccCommandLineInterface::IsCommand(arg, "DTM_MAX_DIST"))
			{
				if (!takeNum(s.dtm.maxDist))
					return cmd.error("Invalid -DTM_MAX_DIST value");
			}
			else if (ccCommandLineInterface::IsCommand(arg, "CONTOURS"))
			{
				if (!takeNum(s.dtm.contour))
					return cmd.error("Invalid -CONTOURS value");
			}
			else if (ccCommandLineInterface::IsCommand(arg, "SPOT_SPACING"))
			{
				if (!takeNum(tmp))
					return cmd.error("Invalid -SPOT_SPACING value");
				s.dtm.spots = tmp > 0;
				s.dtm.spotSpacing = tmp;
			}
			else
				break;
		}
		s.dtm.dxf = formats.contains("dxf");
		s.dtm.xml = formats.contains("xml") || formats.contains("landxml");
		s.dtm.asc = formats.contains("asc");
		const Log log = [&cmd](const QString& m, int level) { cmd.print((level == 2 ? "[SLAM Ground] ERROR: " : "[SLAM Ground] ") + m); };
		const size_t count = cmd.clouds().size();
		for (CLCloudDesc& desc : cmd.clouds())
		{
			if (!desc.pc || !desc.pc->size())
				continue;
			groundcore::Raster dtm;
			if (!classifyCloud(nullptr, nullptr, desc.pc, s, log, dtm))
				return cmd.error("Ground classification failed");
			if (s.dtm.files)
				modelOutputs(nullptr, desc.pc, dtm, s.dtm, perCloud(s.dtm.base, desc.pc, count), log);
			desc.basename += "_GROUND";
		}
		return true;
	}
};

} // namespace

qSlamGround::qSlamGround(QObject* parent)
    : QObject(parent)
    , ccStdPluginInterface(":/CC/plugin/qSlamGround/info.json")
{
}

void qSlamGround::onNewSelection(const ccHObject::Container& selectedEntities)
{
	bool hasCloud = false;
	for (ccHObject* e : selectedEntities)
		if (e && e->isA(CC_TYPES::POINT_CLOUD))
		{
			hasCloud = true;
			break;
		}
	if (m_classifyAction)
		m_classifyAction->setEnabled(hasCloud);
	if (m_modelAction)
		m_modelAction->setEnabled(hasCloud);
}

QList<QAction*> qSlamGround::getActions()
{
	if (!m_classifyAction)
	{
		m_classifyAction = new QAction("Klasifikácia terénu", this);
		m_classifyAction->setToolTip("Body terénu → trieda 2 v poli Classification, výška nad terénom (HeightAboveGround),\n"
		                             "voliteľne model terénu: mesh, DXF s vrstevnicami, LandXML, ASCII grid");
		m_classifyAction->setIcon(getIcon());
		connect(m_classifyAction, &QAction::triggered, this, &qSlamGround::doClassify);

		m_modelAction = new QAction("Model terénu z klasifikácie", this);
		m_modelAction->setToolTip("Model terénu (mesh, DXF, LandXML, ASCII grid) z bodov už klasifikovaných ako terén,\n"
		                          "napríklad po ručných úpravách alebo z leteckého lidaru");
		m_modelAction->setIcon(getIcon());
		connect(m_modelAction, &QAction::triggered, this, &qSlamGround::doModel);
	}
	return {m_classifyAction, m_modelAction};
}

void qSlamGround::registerCommands(ccCommandLineInterface* cmd)
{
	if (cmd)
		cmd->registerCommand(ccCommandLineInterface::Command::Shared(new CommandSlamGround));
}

void qSlamGround::doClassify()
{
	if (!m_app)
		return;
	std::vector<ccPointCloud*> clouds;
	for (ccPointCloud* pc : selectedClouds(m_app))
		if (pc->size())
			clouds.push_back(pc);
	if (clouds.empty())
	{
		m_app->dispToConsole(tag() + "Vyber mračno bodov", ccMainAppInterface::ERR_CONSOLE_MESSAGE);
		return;
	}
	GroundDialog dlg(m_app->getMainWindow(), m_app, clouds);
	if (dlg.exec() != QDialog::Accepted)
		return;
	dlg.saveSettings();
	const GroundSettings s = dlg.settings();
	const Log log = [this](const QString& m, int level) {
		m_app->dispToConsole(tag() + m, level == 2   ? ccMainAppInterface::ERR_CONSOLE_MESSAGE
		                                : level == 1 ? ccMainAppInterface::WRN_CONSOLE_MESSAGE
		                                             : ccMainAppInterface::STD_CONSOLE_MESSAGE);
	};
	log(QString("Územie: %1").arg(s.preset), 0);
	for (ccPointCloud* pc : clouds)
	{
		groundcore::Raster dtm;
		if (!classifyCloud(m_app, m_app->getMainWindow(), pc, s, log, dtm))
			continue;
		modelOutputs(m_app, pc, dtm, s.dtm, s.dtm.files ? perCloud(s.dtm.base, pc, clouds.size()) : QString(), log);
		if (!s.savePath.isEmpty())
		{
			QString path = s.savePath;
			if (clouds.size() > 1)
			{
				const QFileInfo fi(path);
				path = perCloud(fi.path() + "/" + fi.completeBaseName(), pc, clouds.size()) + "." + fi.suffix();
			}
			saveCloudFile(pc, path, m_app->getMainWindow(), log);
		}
		m_app->updateUI();
		m_app->refreshAll();
	}
	m_app->updateUI();
	m_app->refreshAll();
}

void qSlamGround::doModel()
{
	if (!m_app)
		return;
	std::vector<ccPointCloud*> clouds;
	for (ccPointCloud* pc : selectedClouds(m_app))
		if (pc->size() && pc->getNumberOfScalarFields() > 0)
			clouds.push_back(pc);
	if (clouds.empty())
	{
		m_app->dispToConsole(tag() + "Vyber klasifikované mračno (so skalárnym poľom, napr. Classification)", ccMainAppInterface::ERR_CONSOLE_MESSAGE);
		return;
	}
	ModelDialog dlg(m_app->getMainWindow(), clouds.front());
	if (dlg.exec() != QDialog::Accepted)
		return;
	dlg.saveSettings();
	const DtmOutput o = dlg.output();
	if (!o.mesh && !o.files)
	{
		m_app->dispToConsole(tag() + "Nie je zvolený žiadny výstup (mesh alebo súbory)", ccMainAppInterface::WRN_CONSOLE_MESSAGE);
		return;
	}
	const Log log = [this](const QString& m, int level) {
		m_app->dispToConsole(tag() + m, level == 2   ? ccMainAppInterface::ERR_CONSOLE_MESSAGE
		                                : level == 1 ? ccMainAppInterface::WRN_CONSOLE_MESSAGE
		                                             : ccMainAppInterface::STD_CONSOLE_MESSAGE);
	};
	for (ccPointCloud* pc : clouds)
	{
		CCCoreLib::ScalarField* sf = cccompat::sfByName(pc, dlg.field().toStdString());
		if (!sf)
		{
			log(QString("'%1' nemá pole '%2'").arg(pc->getName(), dlg.field()), 2);
			continue;
		}
		const size_t n = pc->size();
		std::vector<uint8_t> g(n, 0);
		size_t ng = 0;
		for (size_t i = 0; i < n; ++i)
		{
			const ScalarType v = sf->getValue(unsigned(i));
			if (std::isfinite(v) && std::lround(v) == dlg.value())
			{
				g[i] = 1;
				++ng;
			}
		}
		if (ng < 3)
		{
			log(QString("'%1': v poli '%2' nie sú body s hodnotou %3").arg(pc->getName(), dlg.field()).arg(dlg.value()), 2);
			continue;
		}
		const float* xyz = reinterpret_cast<const float*>(pc->getPoint(0));
		const groundcore::Raster D = groundcore::modelFromGround(xyz, n, g.data(), dlg.cell(), dlg.maxGap());
		log(QString("'%1': model z %2 bodov terénu").arg(pc->getName()).arg(ng), 0);
		modelOutputs(m_app, pc, D, o, o.files ? perCloud(o.base, pc, clouds.size()) : QString(), log);
	}
	m_app->updateUI();
	m_app->refreshAll();
}
