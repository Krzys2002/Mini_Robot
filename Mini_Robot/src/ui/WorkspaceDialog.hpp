#pragma once

#include <QApplication>
#include <QAbstractButton>
#include <QDialog>
#include <QEvent>
#include <QEventLoop>
#include <QFileDialog>
#include <QFileInfo>
#include <QKeyEvent>
#include <QLabel>
#include <QMessageBox>
#include <QPointer>
#include <QVBoxLayout>
#include <optional>

namespace micro_robot {

inline bool usesSingleWindowWorkspace(const QWidget* widget)
{
    return widget && widget->window()->findChild<QWidget*>(QStringLiteral("workspaceDialogHost"));
}

inline int runWorkspaceDialog(QDialog& dialog)
{
    auto* parent = dialog.parentWidget();
    if (!usesSingleWindowWorkspace(parent)) return dialog.exec();

    auto* window = parent->window();
    auto* host = window->findChild<QWidget*>(QStringLiteral("workspaceDialogHost"));
    if (!host || !host->isVisible()) return QDialog::Rejected;
    // Only the active overlay may open another dialog. Covered overlays stay
    // disabled until their child prompt returns.
    const auto overlays = host->findChildren<QWidget*>(QStringLiteral("workspaceDialogOverlay"), Qt::FindDirectChildrenOnly);
    for (auto* active : overlays) {
        if (active->isEnabled() && !active->isAncestorOf(parent)) return QDialog::Rejected;
    }

    QEventLoop loop;
    const QPointer priorFocus = QApplication::focusWidget();
    class Overlay final : public QWidget {
    public:
        Overlay(QWidget* host, QWidget* window, QDialog& dialog, QEventLoop& loop)
            : QWidget(host), window_(window), dialog_(dialog), loop_(loop)
        {
            setObjectName(QStringLiteral("workspaceDialogOverlay"));
            setAttribute(Qt::WA_StyledBackground);
            setStyleSheet(QStringLiteral("#workspaceDialogOverlay { background-color: rgba(14, 23, 38, 165); }"));
            setGeometry(host->rect());
            qApp->installEventFilter(this);
        }

        bool eventFilter(QObject* watched, QEvent* event) override
        {
            if (watched == parentWidget() && event->type() == QEvent::Resize)
                setGeometry(parentWidget()->rect());
            if (!isVisible() || !isEnabled()) return false;
            if (watched == window_ && event->type() == QEvent::Close) {
                event->ignore();
                dialog_.reject();
                return true;
            }
            if (event->type() != QEvent::KeyPress || QApplication::activePopupWidget()) return false;
            auto* focus = qobject_cast<QWidget*>(watched);
            if (!focus || focus->window() != window_) return false;
            const auto* key = static_cast<QKeyEvent*>(event);
            if (key->key() == Qt::Key_Escape) {
                dialog_.reject();
                return true;
            }
            if ((key->key() != Qt::Key_Tab && key->key() != Qt::Key_Backtab)
                || key->modifiers().testFlag(Qt::ControlModifier)
                || key->modifiers().testFlag(Qt::AltModifier))
                return false;

            const bool backwards = key->key() == Qt::Key_Backtab || key->modifiers().testFlag(Qt::ShiftModifier);
            auto* next = focus;
            do {
                next = backwards ? next->previousInFocusChain() : next->nextInFocusChain();
                if (isAncestorOf(next) && next->isVisible() && next->isEnabled()
                    && (next->focusPolicy() & Qt::TabFocus)) {
                    next->setFocus(backwards ? Qt::BacktabFocusReason : Qt::TabFocusReason);
                    break;
                }
            } while (next != focus);
            return true;
        }

    protected:
        void hideEvent(QHideEvent* event) override
        {
            QWidget::hideEvent(event);
            if (!event->spontaneous() && !window_->isMinimized()) loop_.exit(QDialog::Rejected);
        }

    private:
        QWidget* window_;
        QDialog& dialog_;
        QEventLoop& loop_;
    };

    QList<QPointer<QWidget>> covered;
    for (auto* child : host->findChildren<QWidget*>(Qt::FindDirectChildrenOnly)) {
        if (!child->isWindow() && child->isEnabled()) {
            covered.push_back(child);
            child->setEnabled(false);
        }
    }
    if (auto* connectionControls = window->findChild<QWidget*>(QStringLiteral("workspaceRobotConnectionControls"));
        connectionControls && connectionControls->isEnabled()) {
        covered.push_back(connectionControls);
        connectionControls->setEnabled(false);
    }
    Overlay overlay(host, window, dialog, loop);
    const auto flags = dialog.windowFlags();
    const auto oldTitle = dialog.windowTitle();
    dialog.setParent(&overlay, Qt::Widget);
    if (auto* files = qobject_cast<QFileDialog*>(&dialog))
        files->setOption(QFileDialog::DontUseNativeDialog);
    auto* layout = new QVBoxLayout(&overlay);
    layout->setContentsMargins(16, 16, 16, 16);
    auto* surface = new QWidget(&overlay);
    surface->setAutoFillBackground(true);
    surface->setSizePolicy(QSizePolicy::Preferred, QSizePolicy::Maximum);
    auto* content = new QVBoxLayout(surface);
    if (!oldTitle.isEmpty()) {
        auto* title = new QLabel(oldTitle, surface);
        title->setWordWrap(true);
        auto font = title->font();
        font.setBold(true);
        title->setFont(font);
        content->addWidget(title);
    }
    content->addWidget(&dialog);
    layout->addWidget(surface, 0, Qt::AlignCenter);

    std::optional<int> outcome;
    const auto finished = QObject::connect(&dialog, &QDialog::finished, &loop, [&outcome, &loop](int result) {
        outcome = result;
        loop.exit(result);
    });
    overlay.show();
    overlay.raise();
    dialog.show();
    dialog.setFocus(Qt::OtherFocusReason);
    const int result = outcome ? *outcome : loop.exec(QEventLoop::DialogExec);
    QObject::disconnect(finished);
    dialog.hide();
    dialog.setParent(parent, flags);
    overlay.hide();
    for (auto& child : covered) if (child) child->setEnabled(true);
    if (priorFocus && priorFocus->isVisible()) priorFocus->setFocus(Qt::OtherFocusReason);
    return result;
}

inline QMessageBox::StandardButton workspaceMessage(QWidget* parent, QMessageBox::Icon icon,
    const QString& title, const QString& message, QMessageBox::StandardButtons buttons,
    QMessageBox::StandardButton fallback)
{
    QMessageBox dialog(icon, title, message, buttons, parent);
    dialog.setDefaultButton(fallback);
    auto* cancel = dialog.button(QMessageBox::Cancel);
    if (cancel) dialog.setEscapeButton(cancel);
    const auto answer = static_cast<QMessageBox::StandardButton>(runWorkspaceDialog(dialog));
    if (dialog.button(answer)) return answer;
    return dialog.standardButton(dialog.escapeButton());
}

inline QString selectWorkspaceFile(QFileDialog& dialog)
{
    auto* parent = dialog.parentWidget();
    const bool embedded = usesSingleWindowWorkspace(parent);
    const bool saving = dialog.acceptMode() == QFileDialog::AcceptSave;
    if (embedded) {
        dialog.setOption(QFileDialog::DontUseNativeDialog);
        dialog.setOption(QFileDialog::DontConfirmOverwrite, saving);
    }
    if (runWorkspaceDialog(dialog) != QDialog::Accepted) return {};
    const auto path = dialog.selectedFiles().value(0);
    if (embedded && saving && QFileInfo::exists(path)
        && workspaceMessage(parent, QMessageBox::Question, QStringLiteral("Replace file?"),
               QStringLiteral("%1 already exists. Replace this file?").arg(QFileInfo(path).fileName()),
               QMessageBox::Yes | QMessageBox::Cancel, QMessageBox::Cancel) != QMessageBox::Yes) return {};
    return path;
}

inline QString chooseWorkspaceSaveFile(QWidget* parent, const QString& title, const QString& filter)
{
    QFileDialog dialog(parent, title, {}, filter);
    if (usesSingleWindowWorkspace(parent)) dialog.setOption(QFileDialog::DontUseNativeDialog);
    dialog.setAcceptMode(QFileDialog::AcceptSave);
    dialog.setFileMode(QFileDialog::AnyFile);
    return selectWorkspaceFile(dialog);
}

} // namespace micro_robot
