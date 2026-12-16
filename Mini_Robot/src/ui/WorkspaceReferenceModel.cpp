#include "ui/WorkspaceReferenceModel.hpp"
#include "ui/CalibrationForm.hpp"
#include <limits>
#include <algorithm>
#include <unordered_map>
#include <unordered_set>
namespace micro_robot {
WorkspaceReferenceModel::WorkspaceReferenceModel(WorkspaceCalibrationController& controller,QObject* parent)
    : QAbstractItemModel(parent),controller_(controller)
{
    connect(&controller_,&WorkspaceCalibrationController::changed,this,[this]{refresh();}); refresh();
}
QModelIndex WorkspaceReferenceModel::index(int row, int column, const QModelIndex& parent) const
{
    if (!hasIndex(row, column, parent)) return {};
    // Roots use ID zero. Children store their group row plus one.
    const auto parentId = parent.isValid() ? static_cast<quintptr>(parent.row()) + 1 : 0;
    return createIndex(row, column, parentId);
}
QModelIndex WorkspaceReferenceModel::parent(const QModelIndex& index) const
{
    if (!index.isValid() || index.internalId() == 0) return {};
    return createIndex(static_cast<int>(index.internalId() - 1), 0, quintptr{0});
}
int WorkspaceReferenceModel::rowCount(const QModelIndex& parent) const
{
    if (!parent.isValid()) return static_cast<int>(rows_.size());
    if (parent.column() != 0 || parent.internalId() != 0) return 0;
    return static_cast<int>(rows_[parent.row()].children.size());
}
int WorkspaceReferenceModel::columnCount(const QModelIndex&) const { return ReferenceColumnCount; }
std::optional<std::size_t> WorkspaceReferenceModel::referenceRow(const QModelIndex& index) const
{
    if (!index.isValid()) return {};
    const auto row = index.internalId() == 0 ? rows_[index.row()].reference
        : std::optional{rows_[index.internalId() - 1].children[index.row()]};
    if (row && *row >= controller_.references().size()) return {};
    return row;
}
std::optional<std::uint64_t> WorkspaceReferenceModel::referenceId(const QModelIndex& index) const
{
    if (const auto row = referenceRow(index)) return controller_.references()[*row].id;
    return {};
}
WorkspaceReferenceModel::RemovalSelection WorkspaceReferenceModel::referencesToRemove(const QModelIndexList& selection) const
{
    RemovalSelection result;
    std::unordered_set<std::uint64_t> ids;
    const auto add = [&](std::size_t row) {
        if (row >= controller_.references().size()) return;
        const auto& reference = controller_.references()[row];
        if (!reference.boundary && ids.insert(reference.id).second) {
            result.ids.push_back(reference.id);
            result.includesFit |= !reference.check;
        }
    };
    for (const auto& index : selection) {
        if (!index.isValid()) continue;
        if (const auto row = referenceRow(index)) add(*row);
        else if (index.internalId() == 0) for (const auto child : rows_[index.row()].children) add(child);
    }
    return result;
}
QString WorkspaceReferenceModel::referenceChangeWarning(bool affectsFit) const
{
    QStringList changes;
    const auto& draft = controller_.draftProfile();
    if (draft && affectsFit) changes.push_back(tr("This clears the draft tabletop transform."));
    if (draft && (affectsFit || controller_.boundaryConfirmed())) {
        if (!affectsFit) changes.push_back(tr("This replaces the draft tabletop acquisition."));
        changes.push_back(tr("This discards any camera survey edits tied to that acquisition."));
        if (draft->localization && draft->references)
            changes.push_back(tr("This clears the draft Robot and surveyed reference calibrations."));
        else if (draft->localization)
            changes.push_back(tr("This clears the draft Robot calibration."));
        else if (draft->references)
            changes.push_back(tr("This clears the draft surveyed reference calibration."));
    }
    if (controller_.boardReview()) changes.push_back(tr("This clears the pending board review."));
    return changes.join(QLatin1Char(' '));
}
QVariant WorkspaceReferenceModel::headerData(int section,Qt::Orientation orientation,int role) const
{
    if (role!=Qt::DisplayRole) return {};
    if (orientation==Qt::Vertical) return section+1;
    const QStringList labels{"u (px)","v (px)","x ("+workspaceUnitLabel(unit_)+")","y ("+workspaceUnitLabel(unit_)+")","Check only","Provenance"};
    return section>=0 && section<labels.size()?QVariant{labels[section]}:QVariant{};
}
QVariant WorkspaceReferenceModel::data(const QModelIndex& index,int role) const
{
    if (!index.isValid()) return {};
    const auto reference = referenceRow(index);
    if (!reference) {
        if (index.internalId() != 0 || index.column() != 0 || role != Qt::DisplayRole) return {};
        const auto& row = rows_[index.row()];
        const auto placement = std::find_if(controller_.placements().begin(), controller_.placements().end(),
            [&](const auto& candidate) { return candidate.id == row.placementId; });
        if (placement == controller_.placements().end()) return {};
        const auto label = row.children.size() == 1
            ? tr("Board detection %1 · frame %2 · %3 point")
            : tr("Board detection %1 · frame %2 · %3 points");
        return label.arg(placement->id).arg(placement->frameSequence).arg(row.children.size());
    }
    const auto& r=controller_.references()[*reference];
    if (role==Qt::ToolTipRole && r.source) {
        const auto placement=std::find_if(controller_.placements().begin(),controller_.placements().end(),[&](const auto& p){return p.id==r.source->placementId;});
        if (placement!=controller_.placements().end()) {
            const auto original=generateWorkspaceBoard(*placement,controller_.draftBounds());
            if (r.source->cornerIndex<original.points.size()) {
                const auto& p=original.points[r.source->cornerIndex];
                return QStringLiteral("Placement %1 · source frame %2 · anchor index %3 at (%4,%5) %12 · +columns %6 rad · +rows sign %7.\n"
                                      "Original native pixel (%8,%9); original generated world (%10,%11) %12. Current editable values are shown in the row.\n"
                                      "Original detection, measured anchor/offset and review mask remain in the acquisition record. Shared placement measurements can have correlated errors.")
                    .arg(placement->id).arg(placement->frameSequence).arg(placement->anchorIndex)
                    .arg(placement->anchor.x.value*workspaceUnitsPerMeter(unit_),0,'g',12).arg(placement->anchor.y.value*workspaceUnitsPerMeter(unit_),0,'g',12)
                    .arg(placement->columnAngle.value,0,'g',12).arg(placement->rowDirection)
                    .arg(p.image.u,0,'g',12).arg(p.image.v,0,'g',12).arg(p.world.x.value*workspaceUnitsPerMeter(unit_),0,'g',12).arg(p.world.y.value*workspaceUnitsPerMeter(unit_),0,'g',12).arg(workspaceUnitLabel(unit_));
            }
        }
    }
    if (index.column()==4) return role==Qt::CheckStateRole?QVariant{r.check?Qt::Checked:Qt::Unchecked}:QVariant{};
    if (role!=Qt::DisplayRole && role!=Qt::EditRole && role!=Qt::ToolTipRole) return {};
    if (index.column()==5) {
        if (r.boundary) return QStringLiteral("Boundary #%1").arg(r.id);
        if (r.source) return QStringLiteral("Placement %1 · corner %2 (editable)").arg(r.source->placementId).arg(r.source->cornerIndex);
        return QStringLiteral("Manual #%1").arg(r.id);
    }
    const double values[]{r.point.image.u,r.point.image.v,r.point.world.x.value*workspaceUnitsPerMeter(unit_),r.point.world.y.value*workspaceUnitsPerMeter(unit_)};
    if (index.column()<0 || index.column()>3) return {};
    const auto number = values[index.column()];
    if (!std::isfinite(number)) return QString{};
    return QString::number(number,'g',role==Qt::DisplayRole?12:std::numeric_limits<double>::max_digits10);
}
Qt::ItemFlags WorkspaceReferenceModel::flags(const QModelIndex& index) const
{
    if (!index.isValid()) return Qt::NoItemFlags;
    auto result=Qt::ItemIsEnabled|Qt::ItemIsSelectable;
    const auto row = referenceRow(index);
    if (row && !controller_.references()[*row].boundary) {
        if (index.column()<4) result|=Qt::ItemIsEditable;
        if (index.column()==4) result|=Qt::ItemIsUserCheckable;
    }
    return result;
}
bool WorkspaceReferenceModel::setData(const QModelIndex& index,const QVariant& value,int role)
{
    const auto row = referenceRow(index);
    if (!row || controller_.busy()) return false;
    const auto& r=controller_.references()[*row];
    if (r.boundary) return false;
    auto point=r.point; bool check=r.check;
    const auto revision = controller_.referencesRevision();
    if (index.column()==4 && role==Qt::CheckStateRole) {
        check=value.toInt()==Qt::Checked;
        if (check == r.check) return true;
    }
    else if (index.column()>=0 && index.column()<4 && role==Qt::EditRole) {
        bool valid{};
        const double number = parseWorkspaceLength(value.toString(), &valid);
        if (!valid || !std::isfinite(number)) {
            emit editRejected(QStringLiteral("Enter a finite coordinate in the selected units."));
            return false;
        }
        if (value == data(index, Qt::EditRole)) return true;
        if (index.column()==0) point.image.u=number;
        if (index.column()==1) point.image.v=number;
        if (index.column()==2) point.world.x=Meters{number/workspaceUnitsPerMeter(unit_)};
        if (index.column()==3) point.world.y=Meters{number/workspaceUnitsPerMeter(unit_)};
    } else return false;
    const auto warning = referenceChangeWarning(!r.check || !check);
    if (!warning.isEmpty() &&
        !confirmCalibrationLoss(qobject_cast<QWidget*>(QObject::parent()), tr("Edit calibration reference"), warning)) return false;
    if (revision != controller_.referencesRevision() || !index.isValid()) return false;
    controller_.editReference(*row,point,check);
    return true;
}
void WorkspaceReferenceModel::setLengthUnit(WorkspaceLengthUnit unit)
{
    if (unit==unit_) return;
    unit_=unit;
    emit headerDataChanged(Qt::Horizontal,2,3);
    notifyRowsChanged(2, 3);
}
void WorkspaceReferenceModel::refresh()
{
    if (shownRevision_==controller_.referencesRevision()) return;
    shownRevision_=controller_.referencesRevision();
    std::vector<Row> rows;
    std::unordered_map<std::uint64_t, std::size_t> placementRows;
    const auto& references = controller_.references();
    for (std::size_t i = 0; i < references.size(); ++i) {
        if (const auto source = references[i].source) {
            const auto [position, inserted] = placementRows.try_emplace(source->placementId, rows.size());
            if (inserted) rows.push_back({{}, source->placementId, {}});
            rows[position->second].children.push_back(i);
        } else {
            rows.push_back({i, 0, {}});
        }
    }
    if (rows != rows_) {
        beginResetModel();
        rows_ = std::move(rows);
        endResetModel();
    } else {
        notifyRowsChanged(0, ReferenceColumnCount - 1);
    }
}
void WorkspaceReferenceModel::notifyRowsChanged(int firstColumn, int lastColumn)
{
    if (rows_.empty()) return;
    emit dataChanged(index(0, firstColumn), index(rowCount() - 1, lastColumn));
    for (int row = 0; row < rowCount(); ++row) {
        const auto group = index(row, 0);
        const auto children = rowCount(group);
        if (children != 0) emit dataChanged(index(0, firstColumn, group), index(children - 1, lastColumn, group));
    }
}
} // namespace micro_robot
