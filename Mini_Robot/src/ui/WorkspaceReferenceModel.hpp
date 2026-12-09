#pragma once
#include <limits>
#include "app/WorkspaceCalibrationController.hpp"
#include <QAbstractItemModel>
#include "ui/WorkspaceLengthUnit.hpp"
namespace micro_robot {
// GUI-thread projection of typed application references. No per-cell widgets or
// repeated full-dataset geometry validation; edits go through the service.
class WorkspaceReferenceModel final : public QAbstractItemModel {
    Q_OBJECT
public:
    explicit WorkspaceReferenceModel(WorkspaceCalibrationController& controller, QObject* parent=nullptr);
    QModelIndex index(int row, int column, const QModelIndex& parent = {}) const override;
    QModelIndex parent(const QModelIndex& index) const override;
    int rowCount(const QModelIndex& parent={}) const override;
    int columnCount(const QModelIndex& parent={}) const override;
    QVariant data(const QModelIndex& index,int role=Qt::DisplayRole) const override;
    QVariant headerData(int section,Qt::Orientation orientation,int role=Qt::DisplayRole) const override;
    Qt::ItemFlags flags(const QModelIndex& index) const override;
    bool setData(const QModelIndex& index,const QVariant& value,int role=Qt::EditRole) override;
    [[nodiscard]] std::optional<std::uint64_t> referenceId(const QModelIndex& index) const;
    struct RemovalSelection {
        std::vector<std::uint64_t> ids;
        bool includesFit{};
    };
    [[nodiscard]] RemovalSelection referencesToRemove(const QModelIndexList& selection) const;
    [[nodiscard]] QString referenceChangeWarning(bool affectsFit) const;
    void refresh();
    void setLengthUnit(WorkspaceLengthUnit unit);
signals:
    void editRejected(const QString& message);
private:
    struct Row {
        std::optional<std::size_t> reference;
        std::uint64_t placementId{};
        std::vector<std::size_t> children;
        bool operator==(const Row&) const = default;
    };
    [[nodiscard]] std::optional<std::size_t> referenceRow(const QModelIndex& index) const;
    void notifyRowsChanged(int firstColumn, int lastColumn);
    WorkspaceCalibrationController& controller_;
    WorkspaceLengthUnit unit_{WorkspaceLengthUnit::Meters};
    std::uint64_t shownRevision_{std::numeric_limits<std::uint64_t>::max()};
    std::vector<Row> rows_;
    static constexpr int ReferenceColumnCount=6;
};
} // namespace micro_robot
