#include "GroundDialog.h"
#include "CCCompat.h"

#include <ccHObjectCaster.h>
#include <ccMainAppInterface.h>
#include <ccPointCloud.h>

#include <QCheckBox>
#include <QComboBox>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QFileDialog>
#include <QFileInfo>
#include <QFormLayout>
#include <QHBoxLayout>
#include <QLabel>
#include <QLineEdit>
#include <QPushButton>
#include <QRegularExpression>
#include <QSettings>
#include <QSpinBox>
#include <QVBoxLayout>

#include <algorithm>

namespace
{

QDoubleSpinBox* spin(double lo, double hi, double val, int dec, double step, const QString& suffix, const QString& tip)
{
	auto* sb = new QDoubleSpinBox;
	sb->setRange(lo, hi);
	sb->setDecimals(dec);
	sb->setSingleStep(step);
	sb->setValue(val);
	sb->setSuffix(suffix);
	sb->setToolTip(tip);
	return sb;
}

QString cloudLabel(ccPointCloud* pc)
{
	return QString("%1 (%2 bodov)").arg(pc->getName()).arg(pc->size());
}

//! a line edit + "…" button choosing a file to save
QWidget* fileRow(QLineEdit* edit, const QString& caption, const QString& filter)
{
	auto* w = new QWidget;
	auto* h = new QHBoxLayout(w);
	h->setContentsMargins(0, 0, 0, 0);
	auto* b = new QPushButton(QString::fromUtf8("…"));
	b->setFixedWidth(30);
	h->addWidget(edit, 1);
	h->addWidget(b);
	QObject::connect(b, &QPushButton::clicked, w, [edit, caption, filter, w]() {
		const QString f = QFileDialog::getSaveFileName(w, caption, edit->text(), filter);
		if (!f.isEmpty())
			edit->setText(f);
	});
	return w;
}

struct Preset
{
	const char* name;
	double cell, window, maxStep, maxDrop, tolerance, below, slope, minArea;
};

// keep in sync with test/run_scenes.cpp
const Preset kPresets[] = {
    {"Zástavba – exteriér", 0.25, 6.0, 0.30, 1.0, 0.08, 0.20, 40.0, 25.0},
    {"Interiér budovy", 0.25, 6.0, 0.25, 1.0, 0.06, 0.15, 40.0, 25.0},
    {"Les / vegetácia", 0.25, 4.0, 0.50, 1.0, 0.15, 0.30, 55.0, 25.0},
};
const int kPresetCount = int(sizeof(kPresets) / sizeof(kPresets[0]));
const char* kCustom = "Vlastné";

} // namespace

// =====================================================================================
// terrain model outputs

DtmOutputBox::DtmOutputBox(const QString& settingsGroup, QWidget* parent)
    : QGroupBox("Model terénu (DTM)", parent)
    , m_group(settingsGroup)
{
	QSettings st;
	st.beginGroup(m_group);
	auto* v = new QVBoxLayout(this);
	m_mesh = new QCheckBox("Vytvoriť mesh v CloudCompare");
	m_mesh->setToolTip("Trojuholníková sieť modelu terénu (len tam, kde bol terén nameraný) ako nový objekt pod mračnom");
	m_mesh->setChecked(st.value("mesh", false).toBool());
	v->addWidget(m_mesh);

	m_files = new QGroupBox("Export do súborov");
	m_files->setCheckable(true);
	m_files->setChecked(st.value("files", false).toBool());
	auto* f = new QFormLayout(m_files);
	m_base = new QLineEdit(st.value("base", QString()).toString());
	m_base->setToolTip("Cesta a názov bez prípony – pridá sa .dxf / .xml / .asc.\nPri viacerých mračnách sa pridá aj názov mračna.");
	f->addRow("Súbor:", fileRow(m_base, "Model terénu", "Všetky súbory (*)"));
	auto* fmts = new QWidget;
	auto* fh = new QHBoxLayout(fmts);
	fh->setContentsMargins(0, 0, 0, 0);
	m_dxf = new QCheckBox("DXF");
	m_dxf->setToolTip("Vrstevnice (VRSTEVNICE, VRSTEVNICE_HLAVNE), body a kóty terénu (TEREN_BODY, TEREN_KOTY), voliteľne TIN (TEREN_TIN)");
	m_xml = new QCheckBox("LandXML");
	m_xml->setToolTip("TIN povrch (LandXML 1.2) – import ako terénny model napr. do OpenSite Designer");
	m_asc = new QCheckBox("ASCII grid");
	m_asc->setToolTip("Pravidelná mriežka (ESRI .asc), bez dát = -9999");
	m_dxf->setChecked(st.value("dxf", true).toBool());
	m_xml->setChecked(st.value("xml", true).toBool());
	m_asc->setChecked(st.value("asc", false).toBool());
	fh->addWidget(m_dxf);
	fh->addWidget(m_xml);
	fh->addWidget(m_asc);
	fh->addStretch();
	f->addRow("Formáty:", fmts);
	m_step = spin(0.05, 50, st.value("step", 1.0).toDouble(), 2, 0.25, " m", "Rozostup bodov exportovaného modelu (na okrúhlych súradniciach)");
	f->addRow("Krok mriežky:", m_step);
	m_maxDist = spin(0, 50, st.value("maxDist", 1.0).toDouble(), 2, 0.5, " m",
	                 "Body modelu ďalej ako toto od nameraného terénu sa vynechajú\n(pod autami, budovami, krovím je model len doplnený)");
	f->addRow("Max. od nameraného:", m_maxDist);
	auto* crow = new QWidget;
	auto* ch = new QHBoxLayout(crow);
	ch->setContentsMargins(0, 0, 0, 0);
	m_contour = spin(0, 10, st.value("contour", 0.5).toDouble(), 2, 0.1, " m", "Interval vrstevníc (0 = bez vrstevníc)");
	m_major = new QSpinBox;
	m_major->setRange(0, 20);
	m_major->setValue(st.value("major", 5).toInt());
	m_major->setToolTip("Každá n-tá vrstevnica je hlavná (0 = žiadne hlavné)");
	ch->addWidget(m_contour);
	ch->addWidget(new QLabel("hlavná každá"));
	ch->addWidget(m_major);
	f->addRow("Vrstevnice:", crow);
	auto* srow = new QWidget;
	auto* sh = new QHBoxLayout(srow);
	sh->setContentsMargins(0, 0, 0, 0);
	m_spots = new QCheckBox("body s kótou každých");
	m_spots->setChecked(st.value("spots", true).toBool());
	m_spotSpacing = spin(0.1, 100, st.value("spotSpacing", 5.0).toDouble(), 1, 1, " m", "Body terénu s kótou v pravidelnej sieti (násobok kroku mriežky)");
	sh->addWidget(m_spots);
	sh->addWidget(m_spotSpacing);
	sh->addStretch();
	f->addRow("DXF:", srow);
	m_tin = new QCheckBox("TIN ako 3DFACE");
	m_tin->setChecked(st.value("tin", false).toBool());
	f->addRow("", m_tin);
	v->addWidget(m_files);
}

DtmOutput DtmOutputBox::options() const
{
	DtmOutput o;
	o.mesh = m_mesh->isChecked();
	o.files = m_files->isChecked() && !m_base->text().trimmed().isEmpty();
	o.base = m_base->text().trimmed();
	// a chosen file with an extension: the extension is dropped
	const QString suf = QFileInfo(o.base).suffix().toLower();
	if (suf == "dxf" || suf == "xml" || suf == "asc")
		o.base.chop(suf.size() + 1);
	o.dxf = m_dxf->isChecked();
	o.xml = m_xml->isChecked();
	o.asc = m_asc->isChecked();
	o.step = m_step->value();
	o.maxDist = m_maxDist->value();
	o.contour = m_contour->value();
	o.majorEvery = m_major->value();
	o.spots = m_spots->isChecked();
	o.spotSpacing = m_spotSpacing->value();
	o.tin = m_tin->isChecked();
	return o;
}

void DtmOutputBox::save() const
{
	QSettings st;
	st.beginGroup(m_group);
	st.setValue("mesh", m_mesh->isChecked());
	st.setValue("files", m_files->isChecked());
	st.setValue("base", m_base->text());
	st.setValue("dxf", m_dxf->isChecked());
	st.setValue("xml", m_xml->isChecked());
	st.setValue("asc", m_asc->isChecked());
	st.setValue("step", m_step->value());
	st.setValue("maxDist", m_maxDist->value());
	st.setValue("contour", m_contour->value());
	st.setValue("major", m_major->value());
	st.setValue("spots", m_spots->isChecked());
	st.setValue("spotSpacing", m_spotSpacing->value());
	st.setValue("tin", m_tin->isChecked());
}

// =====================================================================================
// classification dialog

QStringList GroundDialog::presetNames()
{
	QStringList l;
	for (const Preset& p : kPresets)
		l << QString::fromUtf8(p.name);
	return l;
}

bool GroundDialog::presetParams(const QString& name, groundcore::Params& p)
{
	for (const Preset& q : kPresets)
		if (QString::fromUtf8(q.name) == name)
		{
			p.cell = q.cell;
			p.window = q.window;
			p.maxStep = q.maxStep;
			p.maxDrop = q.maxDrop;
			p.tolerance = q.tolerance;
			p.below = q.below;
			p.maxSlopeDeg = q.slope;
			p.minLevelArea = q.minArea;
			p.coarseWindow = 0;
			return true;
		}
	return false;
}

GroundDialog::GroundDialog(QWidget* parent, ccMainAppInterface* app, const std::vector<ccPointCloud*>& clouds)
    : QDialog(parent)
{
	setWindowTitle("Klasifikácia terénu");
	QSettings st;
	st.beginGroup("qSlamGround/Classify");
	m_loading = true;

	bool allNormals = true;
	size_t total = 0;
	for (ccPointCloud* pc : clouds)
	{
		allNormals &= pc->hasNormals();
		total += pc->size();
	}
	if (ccHObject* root = app->dbRootObject())
	{
		ccHObject::Container all;
		root->filterChildren(all, true, CC_TYPES::POINT_CLOUD, true);
		for (ccHObject* e : all)
		{
			ccPointCloud* o = ccHObjectCaster::ToPointCloud(e);
			if (o && std::find(clouds.begin(), clouds.end(), o) == clouds.end() && o->size() >= 2)
				m_others.push_back(o);
		}
	}

	auto* top = new QVBoxLayout(this);
	auto* info = new QLabel(QString("%1: <b>%2</b> (%3 mil. bodov)%4")
	                            .arg(clouds.size() == 1 ? "Mračno" : "Mračná")
	                            .arg(clouds.size() == 1 ? clouds.front()->getName() : QString::number(clouds.size()))
	                            .arg(double(total) / 1e6, 0, 'f', 1)
	                            .arg(allNormals ? QString()
	                                            : QString("<br><font color='#c06000'>Mračno nemá normály – steny a obrubníky sa vylúčia len podľa výšky. "
	                                                      "Lepší výsledok dajú normály (napr. plugin SLAM normály).</font>")));
	info->setWordWrap(true);
	top->addWidget(info);
	auto* cols = new QHBoxLayout;
	top->addLayout(cols);
	auto* left = new QVBoxLayout;
	auto* right = new QVBoxLayout;
	cols->addLayout(left, 1);
	cols->addLayout(right, 1);

	// ---- parameters
	auto* gP = new QGroupBox("Parametre");
	auto* fp = new QFormLayout(gP);
	m_preset = new QComboBox;
	m_preset->addItems(presetNames());
	m_preset->addItem(QString::fromUtf8(kCustom));
	m_preset->setToolTip("Prednastavené hodnoty pre typ územia. Zmena ktoréhokoľvek parametra prepne na „Vlastné“.");
	fp->addRow("Územie:", m_preset);
	m_cell = spin(0.05, 5, st.value("cell", 0.25).toDouble(), 2, 0.05, " m", "Bunka modelu terénu");
	m_window = spin(1, 50, st.value("window", 6.0).toDouble(), 1, 0.5, " m",
	                "Okno robustného filtra. Objekty na teréne (autá, stánky, kry) menšie ako asi polovica okna sa odstránia.\n"
	                "Väčšie okno = odolnejšie, ale menej kopíruje ostré tvary terénu.");
	m_step = spin(0.05, 3, st.value("maxStep", 0.30).toDouble(), 2, 0.05, " m", "Bunka vyššia ako toto nad svojím okolím nie je terén (autá, lavičky, sokle)");
	m_drop = spin(0.1, 10, st.value("maxDrop", 1.0).toDouble(), 2, 0.1, " m", "Bunka nižšia ako toto pod svojím okolím je šum (odrazy, ghosty pod terénom)");
	m_tol = spin(0.01, 1, st.value("tolerance", 0.08).toDouble(), 2, 0.01, " m", "Body najviac takto nad modelom terénu sú terén");
	m_below = spin(0.01, 2, st.value("below", 0.20).toDouble(), 2, 0.05, " m", QString::fromUtf8("… a najviac takto pod ním"));
	m_slope = spin(5, 85, st.value("maxSlope", 40.0).toDouble(), 0, 5, QString::fromUtf8("°"),
	               "Strmšie plochy (podľa normály) nie sú terén – steny, čelá obrubníkov a schodov");
	m_minArea = spin(1, 10000, st.value("minLevelArea", 25.0).toDouble(), 0, 5, QString::fromUtf8(" m²"),
	                 "Terén môže mať viac úrovní (oporné múry, terasy). Samostatná plocha terénu sa ponechá, ak je aspoň takto veľká\n"
	                 "alebo sa po nej chodilo so skenerom (trajektória). Menšie vyvýšené plochy (strechy áut, stánky) nie sú terén.");
	fp->addRow("Bunka modelu:", m_cell);
	fp->addRow("Okno filtra:", m_window);
	fp->addRow("Max. schod terénu:", m_step);
	fp->addRow("Max. pokles (šum):", m_drop);
	fp->addRow("Tolerancia nad:", m_tol);
	fp->addRow("Tolerancia pod:", m_below);
	fp->addRow("Max. sklon terénu:", m_slope);
	fp->addRow("Min. plocha úrovne:", m_minArea);
	m_useN = new QCheckBox("Použiť normály (vylúčiť strmé plochy)");
	m_useN->setChecked(allNormals && st.value("useNormals", true).toBool());
	m_useN->setEnabled(allNormals);
	fp->addRow(m_useN);
	m_refine = new QCheckBox("Spresniť model na povrch terénu");
	m_refine->setToolTip("Model sa posunie z najnižších bodov na stredný povrch terénu v každej bunke:\n"
	                     "presnejšie svahy, obrubníky aj drsný terén (vypnuté = správanie starších pluginov)");
	m_refine->setChecked(st.value("refine", true).toBool());
	fp->addRow(m_refine);
	m_coarse = spin(0, 100, st.value("coarseWindow", 0.0).toDouble(), 0, 2, " m",
	                "Hrubý filter s veľkým oknom pred bežným (0 = vypnutý): odstráni veľké objekty bez ostrej hrany\n"
	                "(rozsiahle kroviny, kopy materiálu). Pozor – môže orezať aj vrcholy násypov a hrebene.");
	fp->addRow("Hrubý filter:", m_coarse);
	left->addWidget(gP);

	// ---- noise
	auto* gN = new QGroupBox("Šum");
	auto* fn = new QFormLayout(gN);
	m_noise = new QCheckBox("Vynechať body tried (pole Classification):");
	m_noise->setToolTip("Body týchto tried (napr. ghosty z Ghost filtra: 7 low noise, 18 high noise) nevstupujú do výpočtu\n"
	                    "a ich trieda sa nemení");
	m_noise->setChecked(st.value("excludeNoise", true).toBool());
	m_noiseClasses = new QLineEdit(st.value("noiseClasses", "7, 18").toString());
	fn->addRow(m_noise);
	fn->addRow("Triedy:", m_noiseClasses);
	left->addWidget(gN);
	left->addStretch();

	// ---- trajectory
	auto* gT = new QGroupBox("Trajektória skenera");
	auto* ft = new QFormLayout(gT);
	m_traj = new QComboBox;
	m_traj->addItem(QString::fromUtf8("— bez trajektórie —"));
	for (ccPointCloud* o : m_others)
		m_traj->addItem(cloudLabel(o));
	m_traj->setToolTip("Mračno polôh skenera. Plochy, po ktorých sa chodilo, sú vždy terén (aj malé terasy a schody)\n"
	                   "a filter ich nikdy neodstráni ako objekt.");
	{
		const QString last = st.value("trajectory", QString()).toString();
		for (int i = 1; i < m_traj->count(); ++i)
			if (!last.isEmpty() && m_others[size_t(i - 1)]->getName() == last)
				m_traj->setCurrentIndex(i);
	}
	m_anchors = new QCheckBox("Plochy pod trajektóriou sú vždy terén");
	m_anchors->setChecked(st.value("anchors", true).toBool());
	ft->addRow("Mračno:", m_traj);
	ft->addRow(m_anchors);
	right->addWidget(gT);

	// ---- external terrain
	m_ext = new QGroupBox("Terén z iného mračna (napr. letecký lidar)");
	m_ext->setCheckable(true);
	m_ext->setChecked(false);
	m_ext->setEnabled(!m_others.empty());
	auto* fe = new QFormLayout(m_ext);
	m_extCloud = new QComboBox;
	for (ccPointCloud* o : m_others)
		m_extCloud->addItem(cloudLabel(o));
	m_extField = new QComboBox;
	m_extClass = new QSpinBox;
	m_extClass->setRange(-100000, 100000);
	m_extClass->setValue(st.value("extClass", 2).toInt());
	m_extAlign = new QCheckBox("Dorovnať výšku na SLAM terén (medián rozdielu)");
	m_extAlign->setChecked(st.value("extAlign", true).toBool());
	m_extReplace = new QCheckBox("Nahradiť terén zo SLAM (inak len doplní, kde SLAM terén nevidí)");
	m_extReplace->setChecked(st.value("extReplace", false).toBool());
	fe->addRow("Mračno:", m_extCloud);
	fe->addRow("Pole:", m_extField);
	fe->addRow("Trieda terénu:", m_extClass);
	fe->addRow(m_extAlign);
	fe->addRow(m_extReplace);
	right->addWidget(m_ext);

	// ---- outputs
	auto* gO = new QGroupBox("Výstup do mračna");
	auto* vo = new QVBoxLayout(gO);
	auto* contract = new QLabel("Pole <b>Classification</b>: terén = 2, bod, ktorý mal 2 a už nie je terén = 1. Triedy 6 a vyššie "
	                            "(budovy, šum, …) a vynechané body sa nemenia.");
	contract->setWordWrap(true);
	vo->addWidget(contract);
	m_hag = new QCheckBox("Pole HeightAboveGround (výška nad terénom)");
	m_hag->setChecked(st.value("hag", true).toBool());
	m_snGround = new QCheckBox("Aj pole „SN Ground“ 0/1 (staršie verzie SLAM normál)");
	m_snGround->setChecked(st.value("snGround", false).toBool());
	vo->addWidget(m_hag);
	vo->addWidget(m_snGround);
	m_save = new QGroupBox("Uložiť klasifikované mračno");
	m_save->setCheckable(true);
	m_save->setChecked(st.value("save", false).toBool());
	auto* fs = new QFormLayout(m_save);
	m_savePath = new QLineEdit(st.value("savePath", QString()).toString());
	m_savePath->setToolTip("Formát podľa prípony: .las / .laz (Classification ako trieda bodu), .bin, …\nPri viacerých mračnách sa pridá názov mračna.");
	fs->addRow("Súbor:", fileRow(m_savePath, "Uložiť mračno", "LAS / LAZ (*.las *.laz);;CloudCompare BIN (*.bin);;Všetky súbory (*)"));
	vo->addWidget(m_save);
	right->addWidget(gO);
	m_dtm = new DtmOutputBox("qSlamGround/ClassifyDtm");
	right->addWidget(m_dtm);
	right->addStretch();

	auto* bb = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel);
	connect(bb, &QDialogButtonBox::accepted, this, &QDialog::accept);
	connect(bb, &QDialogButtonBox::rejected, this, &QDialog::reject);
	top->addWidget(bb);

	// ---- behaviour
	connect(m_preset, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this](int i) { applyPreset(i); });
	for (QDoubleSpinBox* sb : {m_cell, m_window, m_step, m_drop, m_tol, m_below, m_slope, m_minArea})
		connect(sb, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, [this](double) { markCustom(); });
	connect(m_extCloud, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this](int) { fillExtFields(); });
	connect(m_noise, &QCheckBox::toggled, m_noiseClasses, &QWidget::setEnabled);
	m_noiseClasses->setEnabled(m_noise->isChecked());

	{
		const QString lastExt = st.value("external", QString()).toString();
		for (int i = 0; i < m_extCloud->count(); ++i)
			if (!lastExt.isEmpty() && m_others[size_t(i)]->getName() == lastExt)
				m_extCloud->setCurrentIndex(i);
	}
	fillExtFields();
	const int idx = m_preset->findText(st.value("preset", QString::fromUtf8(kPresets[0].name)).toString());
	m_preset->setCurrentIndex(idx >= 0 ? idx : 0);
	if (m_preset->currentIndex() < kPresetCount && idx >= 0)
		applyPreset(m_preset->currentIndex());
	m_loading = false;
}

void GroundDialog::fillExtFields()
{
	m_extField->clear();
	m_extField->addItem(QString::fromUtf8("— všetky body —"));
	const int i = m_extCloud->currentIndex();
	if (i < 0 || size_t(i) >= m_others.size())
		return;
	ccPointCloud* o = m_others[size_t(i)];
	int sel = 0;
	for (unsigned k = 0; k < o->getNumberOfScalarFields(); ++k)
	{
		const QString name = QString::fromStdString(cccompat::sfName(o, int(k)));
		m_extField->addItem(name);
		if (name.compare("Classification", Qt::CaseInsensitive) == 0)
			sel = m_extField->count() - 1;
	}
	m_extField->setCurrentIndex(sel);
}

void GroundDialog::applyPreset(int index)
{
	if (index < 0 || index >= kPresetCount)
		return;
	const Preset& p = kPresets[index];
	const bool was = m_loading;
	m_loading = true;
	m_cell->setValue(p.cell);
	m_window->setValue(p.window);
	m_step->setValue(p.maxStep);
	m_drop->setValue(p.maxDrop);
	m_tol->setValue(p.tolerance);
	m_below->setValue(p.below);
	m_slope->setValue(p.slope);
	m_minArea->setValue(p.minArea);
	m_loading = was;
}

void GroundDialog::markCustom()
{
	if (m_loading)
		return;
	const int c = m_preset->findText(QString::fromUtf8(kCustom));
	if (c >= 0 && m_preset->currentIndex() != c)
	{
		m_preset->blockSignals(true);
		m_preset->setCurrentIndex(c);
		m_preset->blockSignals(false);
	}
}

GroundSettings GroundDialog::settings() const
{
	GroundSettings s;
	s.preset = m_preset->currentText();
	s.p.cell = m_cell->value();
	s.p.window = m_window->value();
	s.p.maxStep = m_step->value();
	s.p.maxDrop = m_drop->value();
	s.p.tolerance = m_tol->value();
	s.p.below = m_below->value();
	s.p.maxSlopeDeg = m_slope->value();
	s.p.minLevelArea = m_minArea->value();
	s.p.useNormals = m_useN->isChecked();
	s.p.refineIterations = m_refine->isChecked() ? 2 : 0;
	s.p.coarseWindow = m_coarse->value();
	s.p.trajectoryAnchors = m_anchors->isChecked();
	s.excludeNoise = m_noise->isChecked();
	s.noiseClasses.clear();
	for (const QString& t : m_noiseClasses->text().split(QRegularExpression("[,;\\s]+"), Qt::SkipEmptyParts))
	{
		bool ok = false;
		const int c = t.toInt(&ok);
		if (ok)
			s.noiseClasses.insert(c);
	}
	if (s.noiseClasses.empty())
		s.excludeNoise = false;
	s.trajectory = m_traj->currentIndex() > 0 ? m_others[size_t(m_traj->currentIndex() - 1)] : nullptr;
	if (m_ext->isEnabled() && m_ext->isChecked() && m_extCloud->currentIndex() >= 0 && size_t(m_extCloud->currentIndex()) < m_others.size())
	{
		s.external = m_others[size_t(m_extCloud->currentIndex())];
		s.extField = m_extField->currentIndex() > 0 ? m_extField->currentText() : QString();
		s.extClass = m_extClass->value();
		s.extAlign = m_extAlign->isChecked();
		s.extReplace = m_extReplace->isChecked();
	}
	s.writeHag = m_hag->isChecked();
	s.writeSnGround = m_snGround->isChecked();
	s.savePath = m_save->isChecked() ? m_savePath->text().trimmed() : QString();
	s.dtm = m_dtm->options();
	return s;
}

void GroundDialog::saveSettings() const
{
	QSettings st;
	st.beginGroup("qSlamGround/Classify");
	st.setValue("preset", m_preset->currentText());
	st.setValue("cell", m_cell->value());
	st.setValue("window", m_window->value());
	st.setValue("maxStep", m_step->value());
	st.setValue("maxDrop", m_drop->value());
	st.setValue("tolerance", m_tol->value());
	st.setValue("below", m_below->value());
	st.setValue("maxSlope", m_slope->value());
	st.setValue("minLevelArea", m_minArea->value());
	if (m_useN->isEnabled())
		st.setValue("useNormals", m_useN->isChecked());
	st.setValue("refine", m_refine->isChecked());
	st.setValue("coarseWindow", m_coarse->value());
	st.setValue("anchors", m_anchors->isChecked());
	st.setValue("excludeNoise", m_noise->isChecked());
	st.setValue("noiseClasses", m_noiseClasses->text());
	st.setValue("trajectory", m_traj->currentIndex() > 0 ? m_others[size_t(m_traj->currentIndex() - 1)]->getName() : QString());
	if (m_extCloud->currentIndex() >= 0 && size_t(m_extCloud->currentIndex()) < m_others.size())
		st.setValue("external", m_others[size_t(m_extCloud->currentIndex())]->getName());
	st.setValue("extClass", m_extClass->value());
	st.setValue("extAlign", m_extAlign->isChecked());
	st.setValue("extReplace", m_extReplace->isChecked());
	st.setValue("hag", m_hag->isChecked());
	st.setValue("snGround", m_snGround->isChecked());
	st.setValue("save", m_save->isChecked());
	st.setValue("savePath", m_savePath->text());
	st.endGroup();
	m_dtm->save();
}

// =====================================================================================
// terrain model from a classified cloud

ModelDialog::ModelDialog(QWidget* parent, ccPointCloud* cloud)
    : QDialog(parent)
{
	setWindowTitle("Model terénu z klasifikácie");
	QSettings st;
	st.beginGroup("qSlamGround/Model");
	auto* v = new QVBoxLayout(this);
	auto* info = new QLabel(QString("Mračno: <b>%1</b><br>Model sa vytvorí z bodov terénu (napr. po ručných úpravách klasifikácie).").arg(cloud->getName()));
	info->setWordWrap(true);
	v->addWidget(info);
	auto* f = new QFormLayout;
	m_field = new QComboBox;
	int sel = -1;
	for (unsigned k = 0; k < cloud->getNumberOfScalarFields(); ++k)
	{
		const QString name = QString::fromStdString(cccompat::sfName(cloud, int(k)));
		m_field->addItem(name);
		if (name.compare("Classification", Qt::CaseInsensitive) == 0)
			sel = m_field->count() - 1;
	}
	if (sel >= 0)
		m_field->setCurrentIndex(sel);
	m_value = new QSpinBox;
	m_value->setRange(-100000, 100000);
	m_value->setValue(st.value("value", 2).toInt());
	m_cell = spin(0.05, 5, st.value("cell", 0.25).toDouble(), 2, 0.05, " m", "Bunka modelu (priemer bodov terénu v bunke)");
	m_gap = spin(0, 100, st.value("maxGap", 2.0).toDouble(), 1, 0.5, " m", "Medzery v teréne do tejto šírky sa doplnia");
	f->addRow("Pole:", m_field);
	f->addRow("Hodnota terénu:", m_value);
	f->addRow("Bunka modelu:", m_cell);
	f->addRow("Doplniť medzery do:", m_gap);
	v->addLayout(f);
	m_dtm = new DtmOutputBox("qSlamGround/ModelDtm");
	v->addWidget(m_dtm);
	auto* bb = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel);
	connect(bb, &QDialogButtonBox::accepted, this, &QDialog::accept);
	connect(bb, &QDialogButtonBox::rejected, this, &QDialog::reject);
	v->addWidget(bb);
}

QString ModelDialog::field() const
{
	return m_field->currentText();
}

int ModelDialog::value() const
{
	return m_value->value();
}

double ModelDialog::cell() const
{
	return m_cell->value();
}

double ModelDialog::maxGap() const
{
	return m_gap->value();
}

DtmOutput ModelDialog::output() const
{
	return m_dtm->options();
}

void ModelDialog::saveSettings() const
{
	QSettings st;
	st.beginGroup("qSlamGround/Model");
	st.setValue("value", m_value->value());
	st.setValue("cell", m_cell->value());
	st.setValue("maxGap", m_gap->value());
	st.endGroup();
	m_dtm->save();
}
