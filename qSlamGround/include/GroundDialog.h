#pragma once
// Dialogs of the SLAM ground plugin: terrain classification and terrain model from a classified cloud.

#include "GroundCore.h"

#include <QDialog>
#include <QGroupBox>
#include <QString>

#include <set>
#include <vector>

class ccMainAppInterface;
class ccPointCloud;
class QCheckBox;
class QComboBox;
class QDoubleSpinBox;
class QLabel;
class QLineEdit;
class QSpinBox;

//! what to make of the terrain model
struct DtmOutput
{
	bool mesh = false;         //!< mesh in CloudCompare
	bool files = false;        //!< files below
	QString base;              //!< path without extension
	bool dxf = true, xml = true, asc = false;
	double step = 1.0;         //!< (m) grid of the exported model
	double maxDist = 1.0;      //!< (m) max. distance of a node from measured terrain
	double contour = 0.5;      //!< (m) contour interval, 0 = none
	int majorEvery = 5;
	bool spots = true;
	double spotSpacing = 5.0;  //!< (m)
	bool tin = false;          //!< 3DFACE in the DXF
};

//! group box with the terrain model outputs (shared by both dialogs)
class DtmOutputBox : public QGroupBox
{
	Q_OBJECT
public:
	DtmOutputBox(const QString& settingsGroup, QWidget* parent = nullptr);
	DtmOutput options() const;
	void save() const;

private:
	QString m_group;
	QCheckBox* m_mesh = nullptr;
	QGroupBox* m_files = nullptr;
	QLineEdit* m_base = nullptr;
	QCheckBox *m_dxf = nullptr, *m_xml = nullptr, *m_asc = nullptr, *m_spots = nullptr, *m_tin = nullptr;
	QDoubleSpinBox *m_step = nullptr, *m_maxDist = nullptr, *m_contour = nullptr, *m_spotSpacing = nullptr;
	QSpinBox* m_major = nullptr;
};

struct GroundSettings
{
	groundcore::Params p;
	QString preset;
	// points left out (noise classes in the field Classification)
	bool excludeNoise = true;
	std::set<int> noiseClasses{7, 18};
	ccPointCloud* trajectory = nullptr;
	// terrain from another cloud
	ccPointCloud* external = nullptr;
	QString extField;          //!< empty: all points of the cloud
	int extClass = 2;
	bool extAlign = true;
	bool extReplace = false;
	// outputs
	bool writeHag = true;
	bool writeSnGround = false; //!< field "SN Ground" 0/1 for older builds of SLAM Normals
	QString savePath;           //!< classified cloud (LAS / LAZ / BIN ...), empty = no
	DtmOutput dtm;
};

class GroundDialog : public QDialog
{
	Q_OBJECT
public:
	GroundDialog(QWidget* parent, ccMainAppInterface* app, const std::vector<ccPointCloud*>& clouds);
	GroundSettings settings() const;
	void saveSettings() const;

	//! preset values (also used by the command line)
	static bool presetParams(const QString& name, groundcore::Params& p);
	static QStringList presetNames();

private:
	void applyPreset(int index);
	void markCustom();
	void fillExtFields();

	std::vector<ccPointCloud*> m_others;
	QComboBox* m_preset = nullptr;
	QDoubleSpinBox *m_cell = nullptr, *m_window = nullptr, *m_step = nullptr, *m_drop = nullptr, *m_tol = nullptr, *m_below = nullptr,
	               *m_slope = nullptr, *m_minArea = nullptr, *m_coarse = nullptr;
	QCheckBox *m_useN = nullptr, *m_refine = nullptr, *m_anchors = nullptr;
	QCheckBox* m_noise = nullptr;
	QLineEdit* m_noiseClasses = nullptr;
	QComboBox* m_traj = nullptr;
	QGroupBox* m_ext = nullptr;
	QComboBox *m_extCloud = nullptr, *m_extField = nullptr;
	QSpinBox* m_extClass = nullptr;
	QCheckBox *m_extAlign = nullptr, *m_extReplace = nullptr;
	QCheckBox *m_hag = nullptr, *m_snGround = nullptr;
	QGroupBox* m_save = nullptr;
	QLineEdit* m_savePath = nullptr;
	DtmOutputBox* m_dtm = nullptr;
	bool m_loading = false;
};

//! terrain model from an already classified cloud (e.g. after manual edits)
class ModelDialog : public QDialog
{
	Q_OBJECT
public:
	ModelDialog(QWidget* parent, ccPointCloud* cloud);
	QString field() const;
	int value() const;
	double cell() const;
	double maxGap() const;
	DtmOutput output() const;
	void saveSettings() const;

private:
	QComboBox* m_field = nullptr;
	QSpinBox* m_value = nullptr;
	QDoubleSpinBox *m_cell = nullptr, *m_gap = nullptr;
	DtmOutputBox* m_dtm = nullptr;
};
