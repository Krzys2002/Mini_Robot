#pragma once

#include "ui/WorkspaceDialog.hpp"
#include <QFileDialog>

namespace micro_robot {

enum class ProfileFileKind { Camera, Workspace };

inline QString chooseProfileFile(QWidget* parent, ProfileFileKind kind, QFileDialog::AcceptMode mode)
{
    const bool camera = kind == ProfileFileKind::Camera;
    const auto type = camera ? QStringLiteral("camera profile") : QStringLiteral("workspace profile");
    const auto suffix = camera ? QStringLiteral("intrinsics") : QStringLiteral("workspace");
    const bool saving = mode == QFileDialog::AcceptSave;
    auto title = saving ? QStringLiteral("Save %1 as").arg(type)
                        : QStringLiteral("Load %1 from file").arg(type);
    if (!camera) title += QStringLiteral(" (keep any linked .acquisition file beside it)");
    QFileDialog dialog(parent, title);
    if (usesSingleWindowWorkspace(parent)) dialog.setOption(QFileDialog::DontUseNativeDialog);
    dialog.setAcceptMode(mode);
    dialog.setFileMode(saving ? QFileDialog::AnyFile : QFileDialog::ExistingFile);
    const auto filter = QStringLiteral("%1 (*.%2)").arg(type, suffix);
    dialog.setNameFilter(saving ? filter : filter + QStringLiteral(";;All files (*)"));
    if (saving) dialog.setDefaultSuffix(suffix);
    return selectWorkspaceFile(dialog);
}

} // namespace micro_robot
