#pragma once

#include "ccStdPluginInterface.h"

//! SLAM ground: terrain classification of SLAM point clouds (ASPRS class 2 in the field
//! Classification + HeightAboveGround), terrain model (mesh, DXF contours, LandXML TIN, ASCII grid)
class qSlamGround : public QObject, public ccStdPluginInterface
{
	Q_OBJECT
	Q_INTERFACES(ccPluginInterface ccStdPluginInterface)
	Q_PLUGIN_METADATA(IID "cccorp.cloudcompare.plugin.qSlamGround" FILE "../info.json")

public:
	explicit qSlamGround(QObject* parent = nullptr);
	~qSlamGround() override = default;

	void onNewSelection(const ccHObject::Container& selectedEntities) override;
	QList<QAction*> getActions() override;
	void registerCommands(ccCommandLineInterface* cmd) override;

private:
	void doClassify();
	void doModel();

	QAction* m_classifyAction = nullptr;
	QAction* m_modelAction = nullptr;
};
