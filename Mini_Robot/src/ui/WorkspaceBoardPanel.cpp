#include "ui/WorkspaceBoardPanel.hpp"
#include "ui/CalibrationForm.hpp"
#include "ui/CalibrationImageView.hpp"
#include <QCheckBox>
#include <QComboBox>
#include <QGridLayout>
#include <QHeaderView>
#include <QLabel>
#include <QLineEdit>
#include <QPushButton>
#include <QSignalBlocker>
#include <QTableWidget>
#include <QVBoxLayout>
#include <numbers>
#include <QPainter>
#include <cmath>
#include <algorithm>
namespace micro_robot {
namespace {
// The labelled crop uses the original native coordinates for drawing and picking.
class WorkspaceBoardZoom final : public CameraImageView {
public:
    WorkspaceBoardZoom(WorkspaceCalibrationController& controller, std::function<std::size_t()> anchor,
                       std::function<void(std::size_t)> picked, bool cropToBoard, QWidget* parent)
        : CameraImageView(parent), controller_(controller), anchor_(std::move(anchor)), cropToBoard_(cropToBoard)
    {
        setObjectName(QStringLiteral("workspaceBoardZoom"));
        setMinimumHeight(215);
        setMaximumHeight(295);
        setPointPickingEnabled(true);
        setEmptyMessage(QStringLiteral("Freeze a frame and detect the board to see its corners"));
        setImageAppearance(QColor{25, 28, 33}, true);
        connect(this, &CameraImageView::imagePicked, this, [this, picked = std::move(picked)](double u, double v) {
            if (controller_.busy()) return;
            const auto position = imageToView({u, v});
            double distance = WorkspaceBoardAnchorPickRadiusPixels;
            std::optional<std::size_t> selected;
            for (std::size_t i = 0; i < points_.size(); ++i) {
                const auto delta = imageToView(points_[i]) - position;
                const double next = std::hypot(delta.x(), delta.y());
                if (next < distance) {
                    distance = next;
                    selected = i;
                }
            }
            if (selected) picked(*selected);
        });
    }

    void refreshImage()
    {
        const auto frame = controller_.frozenFrame();
        points_.clear();
        if (frame && controller_.boardReview()) {
            for (const auto& point : controller_.boardPoints()) points_.push_back(point.image);
        } else if (frame && controller_.detectedBoard()) {
            points_ = controller_.detectedBoard()->detected;
        }
        setFrame(frame);
        if (cropToBoard_ && !points_.empty()) {
            double loU = frame->width, loV = frame->height, hiU = 0, hiV = 0;
            for (const auto& point : points_) {
                loU = std::min(loU, point.u);
                loV = std::min(loV, point.v);
                hiU = std::max(hiU, point.u);
                hiV = std::max(hiV, point.v);
            }
            const double margin = WorkspaceBoardZoomMarginPixels;
            setImageRegion(QRectF{QPointF{loU + 0.5 - margin, loV + 0.5 - margin},
                                  QPointF{hiU + 0.5 + margin, hiV + 0.5 + margin}});
        } else {
            setImageRegion({});
        }
        update();
    }

    void setCropToBoard(bool crop)
    {
        cropToBoard_ = crop;
        refreshImage();
    }

protected:
    void paintImageOverlay(QPainter& painter) override
    {
        for (std::size_t i = 0; i < points_.size(); ++i) {
            const bool excluded = controller_.boardReview() && !controller_.boardReview()->included[i];
            painter.setPen(QPen(excluded ? Qt::gray : Qt::cyan, 2));
            paintCameraPoint(painter, imageToView(points_[i]), 4, QString::number(i), {5, -5});
        }
        const auto index = anchor_();
        if (index >= points_.size()) return;
        const auto anchor = imageToView(points_[index]);
        painter.setPen(QPen(Qt::magenta, 2));
        paintCameraPoint(painter, anchor, 8, QStringLiteral("Anchor"), {8, 12});
        if (!controller_.boardReview()) return;

        const auto columns = static_cast<std::size_t>(WorkspaceBoardTarget.columns);
        const bool lastColumn = index % columns + 1 == columns, lastRow = index + columns >= points_.size();
        const auto column = lastColumn ? anchor - imageToView(points_[index - 1]) : imageToView(points_[index + 1]) - anchor;
        const auto row = lastRow ? anchor - imageToView(points_[index - columns]) : imageToView(points_[index + columns]) - anchor;
        const auto arrow = [&](QPointF direction, bool last, QColor color) {
            const auto start = last ? anchor - direction * 0.8 : anchor;
            const auto tip = last ? anchor : anchor + direction * 0.8;
            const double length = std::hypot(direction.x(), direction.y());
            if (length == 0) return;
            const auto unit = direction / length;
            const QPointF normal{-unit.y(), unit.x()};
            painter.setPen(QPen(color, 2));
            painter.drawLine(start, tip);
            painter.drawLine(tip, tip - unit * 8 + normal * 4);
            painter.drawLine(tip, tip - unit * 8 - normal * 4);
        };
        arrow(column, lastColumn, Qt::red);
        arrow(row, lastRow, Qt::yellow);
    }

private:
    WorkspaceCalibrationController& controller_;
    std::function<std::size_t()> anchor_;
    std::vector<ImageCorner> points_;
    bool cropToBoard_;
};
} // namespace
WorkspaceBoardPanel::WorkspaceBoardPanel(WorkspaceCalibrationController& controller,
    std::function<std::optional<std::uint64_t>()> selectedReference, QWidget* parent, QWidget* visualPage)
    : QWidget(parent),controller_(controller),selectedReference_(std::move(selectedReference))
{
    setObjectName("workspaceBoardPanel");
    auto* content = new QVBoxLayout(this);
    auto* help = new QLabel(QStringLiteral("Keep the 9×6 inner-corner board flat and the camera and table fixed. "
        "For each placement, measure the corner spacing, anchor position and orientation."), this);
    help->setWordWrap(true); content->addWidget(help);
    auto* actions=new QVBoxLayout;
    auto button=[&](const char* name,const char* text) { auto* b=new QPushButton(text,this); b->setObjectName(name); actions->addWidget(b); return b; };
    freeze_=button("workspaceBoardFreeze","Freeze board frame");
    detect_=button("workspaceBoardDetect","Detect board");
    review_=button("workspaceBoardReview","Review geometry");
    freeze_->setToolTip(QStringLiteral("Freeze the next board frame while keeping imported points."));
    detect_->setToolTip(QStringLiteral("Detect corners in the current frozen frame."));
    content->addLayout(actions);
    settings_=new QWidget(this); auto* grid=new QGridLayout(settings_);
    grid->setColumnStretch(0, 1);
    grid->setColumnStretch(1, 1);
    fields_=new CalibrationForm(this);
    auto number=[&](const char* name,double lo,double hi,bool length,std::optional<double> fallback={}) {
        auto* field=new QLineEdit(settings_);
        field->setObjectName(name);
        fields_->watch(field,[field]{return field->text();},[=,this] {
            const double scale=length ? workspaceUnitsPerMeter(unit_) : 1.0;
            const double value=CalibrationForm::value(field,fallback.value_or(std::numeric_limits<double>::quiet_NaN()));
            return std::isfinite(value) && value>=lo*scale && value<=hi*scale ? QString{}
                : QStringLiteral("Enter a number between %1 and %2.").arg(lo*scale).arg(hi*scale);
        });
        return field;
    };
    anchor_=new QLineEdit(settings_);
    anchor_->setObjectName("workspaceBoardAnchorIndex");
    fields_->watch(anchor_,[this]{return anchor_->text();},[this] {
        if (anchor_->text().trimmed().isEmpty()) return QString{};
        bool ok=false;
        const int index=anchor_->text().toInt(&ok);
        const int limit=WorkspaceBoardTarget.columns*WorkspaceBoardTarget.rows;
        return ok && index>=0 && index<limit ? QString{}
            : QStringLiteral("Enter a corner index between 0 and %1.").arg(limit-1);
    });
    x_=number("workspaceBoardAnchorX",-MaximumAnchorMeters,MaximumAnchorMeters,true);
    y_=number("workspaceBoardAnchorY",-MaximumAnchorMeters,MaximumAnchorMeters,true);
    angle_=number("workspaceBoardColumnAngle",-MaximumAngleDegrees,MaximumAngleDegrees,false,0);
    spacing_=number("workspaceBoardSpacing",MinimumSpacingMeters,MaximumSpacingMeters,true);
    rowDirection_=new QComboBox(settings_); rowDirection_->setObjectName("workspaceBoardRowDirection");
    rowDirection_->addItems({"Choose direction…","+rows = +90° from +columns","+rows = -90° from +columns"});
    rowDirection_->setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon);
    rowDirection_->setMinimumContentsLength(8);
    auto labelled=[&](QWidget* input,const QString& name,int row,int column,bool length=false,int span=1) {
        auto* group=new QWidget(settings_); auto* box=new QVBoxLayout(group); box->setContentsMargins(0,0,0,0);
        auto* label=new QLabel(name,group); label->setBuddy(input);
        label->setWordWrap(true);
        if (length) label->setProperty("workspaceLengthLabel",name);
        box->addWidget(label); box->addWidget(input); grid->addWidget(group,row,column,1,span);
    };
    labelled(anchor_,"Anchor corner index · blank uses 0",0,0);
    labelled(spacing_,"Measured corner spacing",0,1,true);
    labelled(x_,"Anchor X / measured offset",1,0,true);
    labelled(y_,"Anchor Y / measured offset",1,1,true);
    labelled(angle_,"+columns angle from +X (°) · blank uses 0",2,0);
    labelled(rowDirection_,"Board row direction",2,1);
    reverseColumns_=new QCheckBox("Reverse detector columns",settings_); reverseColumns_->setObjectName("workspaceBoardReverseColumns");
    reverseRows_=new QCheckBox("Reverse detector rows",settings_); reverseRows_->setObjectName("workspaceBoardReverseRows");
    relative_=new QCheckBox("Relative to reference",settings_); relative_->setObjectName("workspaceBoardRelative");
    reference_=new QPushButton("Use selected reference",settings_); reference_->setObjectName("workspaceBoardUseReference");
    reference_->setToolTip(QStringLiteral("Select an individual reference in Tabletop transform first."));
    grid->addWidget(reverseColumns_, 3, 0, 1, 2);
    grid->addWidget(reverseRows_, 4, 0, 1, 2);
    grid->addWidget(relative_, 5, 0, 1, 2);
    grid->addWidget(reference_, 6, 0, 1, 2);
    note_=new QLineEdit(settings_);
    note_->setObjectName("workspaceBoardNote");
    labelled(note_,"Measurement / setup note",7,0,false,2);
    content->addWidget(settings_);
    details_=new QLabel(this); details_->setObjectName("workspaceBoardDetails"); details_->setWordWrap(true); content->addWidget(details_);
    auto* visualLayout = content;
    if (visualPage) {
        visualLayout = new QVBoxLayout(visualPage);
        visualLayout->setContentsMargins(4, 4, 4, 4);
    }
    auto* zoom=new WorkspaceBoardZoom(controller_,[this]{return static_cast<std::size_t>(anchor_->text().toInt());},
        [this](std::size_t index){anchor_->setText(QString::number(index));}, !visualPage, visualPage ? visualPage : this);
    if (visualPage) {
        zoom->setMaximumHeight(QWIDGETSIZE_MAX);
        boardPreview_ = zoom;
    }
    auto* zoomCaption = new QLabel(visualPage ? visualPage : this);
    zoomCaption->setWordWrap(true);
    visualLayout->addWidget(zoomCaption);
    visualLayout->addWidget(zoom->createControls(visualPage ? visualPage : this, false, QStringLiteral("workspaceBoardImage")));
    visualLayout->addWidget(zoom, 1);
    auto* crop = new QCheckBox(QStringLiteral("Zoom to detected board"), visualPage ? visualPage : this);
    crop->setChecked(!visualPage);
    visualLayout->insertWidget(visualLayout->count() - 1, crop);
    connect(crop, &QCheckBox::toggled, zoom, &WorkspaceBoardZoom::setCropToBoard);
    const auto updateZoom = [this, zoom, zoomCaption, crop] {
        zoom->refreshImage();
        crop->setEnabled(controller_.detectedBoard().has_value() || controller_.boardReview().has_value());
        zoomCaption->setText(controller_.boardReview()
            ? QStringLiteral("Click to select the anchor. Red arrow +columns · yellow arrow +rows.")
            : QStringLiteral("Detector order. Review measured geometry to establish the board axes."));
    };
    connect(&controller_, &WorkspaceCalibrationController::changed, zoom, updateZoom);
    updateZoom();
    connect(anchor_,&QLineEdit::editingFinished,zoom,[zoom]{zoom->update();});
    connect(anchor_,&QLineEdit::textChanged,zoom,[anchor=anchor_,zoom]{if (!anchor->hasFocus()) zoom->update();});
    points_=new QTableWidget(0,7,this); points_->setObjectName("workspaceBoardPoints");
    points_->setHorizontalHeaderLabels({"Index","u px","v px","x m","y m","Include","Review status"});
    points_->horizontalHeader()->setSectionResizeMode(QHeaderView::Stretch); points_->setMaximumHeight(200); content->addWidget(points_);
    identity_=new QCheckBox("Confirm reviewed placement", this);
    identity_->setToolTip(QStringLiteral("Confirm that you verified the anchor, axes, ordering, and included corners."));
    identity_->setObjectName("workspaceBoardIdentityConfirmed"); content->addWidget(identity_);
    auto* footer=new QVBoxLayout;
    check_=new QCheckBox("Check-only placement",this);
    check_->setObjectName("workspaceBoardCheck");
    check_->setToolTip(QStringLiteral("Use independently measured points held out of the fit."));
    footer->addWidget(check_);
    footer->addStretch();
    import_=new QPushButton("Import reviewed placement",this); import_->setObjectName("workspaceBoardImport"); footer->addWidget(import_); content->addLayout(footer);
    connect(freeze_,&QPushButton::clicked,this,[this] {
        if (confirmReplacingReview("Freeze next board frame?", true)) controller_.freezeBoard();
    });
    connect(detect_,&QPushButton::clicked,this,[this] {
        if (confirmReplacingReview("Detect board again?", true)) controller_.detectBoard();
    });
    connect(review_,&QPushButton::clicked,this,[this]{review();});
    connect(import_,&QPushButton::clicked,this,[this] {
        if (reviewDirty_) return;
        const auto revision = controller_.referencesRevision();
        const auto boardRevision = controller_.boardRevision();
        if (const auto& draft = controller_.draftProfile()) {
            auto warning = QStringLiteral("Importing this placement invalidates the current transform or Check verification.");
            warning += QStringLiteral(" It discards any camera survey edits tied to the current tabletop acquisition.");
            if (draft->localization)
                warning += QStringLiteral(" It also clears the linked Robot calibration draft.");
            if (draft->references)
                warning += QStringLiteral(" It also clears the surveyed reference draft.");
            if (!confirmCalibrationLoss(this, "Change tabletop references?", warning)) return;
        }
        if (revision != controller_.referencesRevision() || boardRevision != controller_.boardRevision()) return;
        controller_.importBoardPlacement(check_->isChecked(),identity_->isChecked());
    });
    for (auto* field:{x_,y_,angle_,spacing_,anchor_,note_})
        connect(field,&QLineEdit::textChanged,this,[this]{edited();});
    connect(rowDirection_,&QComboBox::currentIndexChanged,this,[this]{edited();});
    for (auto* box:{reverseColumns_,reverseRows_,relative_}) connect(box,&QCheckBox::toggled,this,[this]{edited();});
    const auto metadata = [&](const char* name, const QString& label, int row, int column, bool length) {
        auto* field = new QLineEdit(settings_);
        field->setObjectName(QString::fromLatin1(name));
        if (length) field->setPlaceholderText(QStringLiteral("Blank = unknown"));
        labelled(field, label, row, column, length);
        connect(field, &QLineEdit::textChanged, this, [this] { edited(); });
        return field;
    };
    surface_ = metadata("workspaceBoardSurfaceElevation", "Corner height above tabletop", 8, 0, true);
    elevationMethod_ = metadata("workspaceBoardElevationMethod", "Elevation measurement method", 8, 1, false);
    boardThickness_ = metadata("workspaceBoardThickness", "Board thickness", 9, 0, true);
    backingThickness_ = metadata("workspaceBoardBackingThickness", "Backing thickness", 9, 1, true);
    for (auto* field:{note_, elevationMethod_}) fields_->watch(field,[field]{return field->text();},[field] {
        return field->text().toUtf8().size() <= static_cast<qsizetype>(MaximumWorkspacePlacementNoteBytes) ? QString{}
            : QStringLiteral("Measurement note exceeds the supported length.");
    });
    for (auto* field:{surface_,boardThickness_,backingThickness_}) fields_->watch(field,[field]{return field->text();},[=,this] {
        if (field->text().trimmed().isEmpty()) return QString{};
        const double value=CalibrationForm::value(field);
        if (!std::isfinite(value) || (field!=surface_ && value<0))
            return QStringLiteral("Enter a valid measured length or leave blank.");
        if (field==surface_ && elevationMethod_->text().trimmed().isEmpty())
            return QStringLiteral("Add the measurement method for a known surface elevation.");
        return QString{};
    });
    connect(reference_,&QPushButton::clicked,this,[this]{relativeId_=selectedReference_(); edited();});
    connect(check_,&QCheckBox::toggled,this,[this]{identity_->setChecked(false);});
    connect(identity_,&QCheckBox::toggled,this,[this]{refresh();});
    connect(points_,&QTableWidget::itemChanged,this,[this](QTableWidgetItem* item) {
        if (item->column()!=5) return;
        identity_->setChecked(false);
        controller_.setBoardPointIncluded(static_cast<std::size_t>(item->row()),item->checkState()==Qt::Checked);
    });
    connect(&controller_,&WorkspaceCalibrationController::changed,this,[this]{refresh();}); refresh();
}
void WorkspaceBoardPanel::showLiveFrame(FramePtr frame)
{
    if (boardPreview_ && !controller_.frozenFrame()) boardPreview_->setFrame(std::move(frame));
}

void WorkspaceBoardPanel::setLengthUnit(WorkspaceLengthUnit unit,bool recalculate)
{
    const double scale=workspaceUnitsPerMeter(unit),ratio=scale/workspaceUnitsPerMeter(unit_);
    preserveInputs_=true;
    if (recalculate) for (auto* field:{x_,y_,spacing_,surface_,boardThickness_,backingThickness_}) {
        const QSignalBlocker block(field); bool ok=false;
        const double value=parseWorkspaceLength(field->text(),&ok);
        if (ok && std::isfinite(value)) field->setText(workspaceLengthText(value*ratio));
    }
    unit_=unit;
    points_->setHorizontalHeaderLabels({"Index","u px","v px","x ("+workspaceUnitLabel(unit)+")",
        "y ("+workspaceUnitLabel(unit)+")","Include","Review status"});
    if (!recalculate) edited();
    shownRevision_=std::numeric_limits<std::uint64_t>::max(); refresh();
}
void WorkspaceBoardPanel::edited()
{
    reviewDirty_=true;
    identity_->setChecked(false);
    refresh();
    if (controller_.boardReview()) details_->setText("Review measured geometry again before importing the changed placement.");
}
bool WorkspaceBoardPanel::confirmReplacingReview(const QString& title, bool replaceDetection)
{
    const auto revision = controller_.boardRevision();
    if (replaceDetection && controller_.detectedBoard()) {
        return confirmCalibrationLoss(this, title,
            "This replaces the current board detection and discards any pending review and inclusion choices.")
            && revision == controller_.boardRevision();
    }
    return !controller_.boardReview() || (confirmCalibrationLoss(this, title,
        "This action discards the pending board review and its inclusion choices.")
        && revision == controller_.boardRevision());
}
void WorkspaceBoardPanel::review()
{
    if (relative_->isChecked() && !relativeId_) { details_->setText("Select a reference row and press Use selected reference first."); return; }
    const auto error=fields_->validate();
    if (!error.isEmpty()) { details_->setText(error); return; }
    if (rowDirection_->currentIndex()==0) { details_->setText("Choose the measured board row direction."); return; }
    if (!confirmReplacingReview("Replace board review?")) return;
    const double scale=workspaceUnitsPerMeter(unit_);
    WorkspaceBoardPlacement p;
    p.anchorIndex=static_cast<std::size_t>(anchor_->text().toInt());
    p.anchor={Meters{CalibrationForm::value(x_)/scale},Meters{CalibrationForm::value(y_)/scale}};
    p.columnAngle=Radians{CalibrationForm::value(angle_,0)*std::numbers::pi/180};
    p.rowDirection=rowDirection_->currentIndex()==1?1:rowDirection_->currentIndex()==2?-1:0;
    p.reverseColumns=reverseColumns_->isChecked(); p.reverseRows=reverseRows_->isChecked();
    p.target.squareSizeMeters=CalibrationForm::value(spacing_)/scale;
    p.note=note_->text().toStdString();
    auto measurement=[scale](QLineEdit* field)->std::optional<double> {
        if (field->text().trimmed().isEmpty()) return {};
        return CalibrationForm::value(field)/scale;
    };
    p.surfaceElevationMeters=measurement(surface_);
    p.boardThicknessMeters=measurement(boardThickness_);
    p.backingThicknessMeters=measurement(backingThickness_);
    p.elevationMethod=elevationMethod_->text().toStdString();
    if (relative_->isChecked()) { p.relativeReferenceId=relativeId_; p.measuredOffset=p.anchor; }
    reviewDirty_=false;
    controller_.reviewBoardPlacement(std::move(p));
}
void WorkspaceBoardPanel::refresh()
{
    const bool idle=!controller_.busy(); settings_->setEnabled(idle);
    freeze_->setEnabled(idle && controller_.boundaryConfirmed() && controller_.canFreeze());
    detect_->setEnabled(controller_.canDetectBoard()); review_->setEnabled(controller_.canReviewBoard());
    identity_->setEnabled(!reviewDirty_ && controller_.canImportBoard()); points_->setEnabled(idle && !reviewDirty_);
    import_->setEnabled(!reviewDirty_ && controller_.canImportBoard() && identity_->isChecked());
    if (shownRevision_==controller_.boardRevision()) return;
    shownRevision_=controller_.boardRevision();
    if (frameId_!=controller_.frameId()) {
        frameId_=controller_.frameId(); relativeId_.reset();
        const QSignalBlocker a(x_),b(y_),c(angle_),d(anchor_),e(rowDirection_),f(reverseColumns_),g(reverseRows_),h(relative_),
            j(note_),k(spacing_),l(surface_),m(boardThickness_),n(backingThickness_),o(elevationMethod_);
        if (!preserveInputs_) {
            for (auto* field:{x_,y_,angle_,anchor_,spacing_,note_,surface_,boardThickness_,backingThickness_,elevationMethod_}) {
                field->clear();
                field->setStyleSheet({});
                field->setToolTip({});
            }
            rowDirection_->setCurrentIndex(0);
            reverseColumns_->setChecked(false); reverseRows_->setChecked(false); relative_->setChecked(false);
        } else { relative_->setChecked(false); }
    }
    if (!preserveInputs_) { const QSignalBlocker b(identity_); identity_->setChecked(false); }
    import_->setEnabled(!reviewDirty_ && controller_.canImportBoard() && identity_->isChecked());
    const QSignalBlocker block(points_); points_->setRowCount(0);
    if (const auto& p=controller_.boardReview()) {
        details_->setText(QStringLiteral("Placement %1 · frame %2 · resolved anchor (%3,%4) %8 · +columns %5 rad · +rows sign %6 · %7 stored placements. "
                                        "Original detection and the explicit exclusion mask are retained.")
            .arg(p->id).arg(p->frameSequence).arg(p->anchor.x.value*workspaceUnitsPerMeter(unit_)).arg(p->anchor.y.value*workspaceUnitsPerMeter(unit_)).arg(p->columnAngle.value).arg(p->rowDirection).arg(controller_.placements().size()).arg(workspaceUnitLabel(unit_)));
        for (std::size_t i=0;i<controller_.boardPoints().size();++i) {
            const auto& pair=controller_.boardPoints()[i]; const int row=points_->rowCount(); points_->insertRow(row);
            const double values[]{static_cast<double>(i),pair.image.u,pair.image.v,pair.world.x.value*workspaceUnitsPerMeter(unit_),pair.world.y.value*workspaceUnitsPerMeter(unit_)};
            for (int c=0;c<5;++c) { auto* item=new QTableWidgetItem(QString::number(values[c],'g',12)); item->setFlags(Qt::ItemIsEnabled|Qt::ItemIsSelectable); points_->setItem(row,c,item); }
            const auto rejection=controller_.boardAssessment()[i];
            auto* include=new QTableWidgetItem; include->setFlags(rejection==WorkspaceReferenceRejection::None?Qt::ItemIsEnabled|Qt::ItemIsUserCheckable:Qt::ItemIsEnabled);
            include->setCheckState(p->included[i]?Qt::Checked:Qt::Unchecked); points_->setItem(row,5,include);
            auto* status=new QTableWidgetItem(rejection==WorkspaceReferenceRejection::None?"Reviewed candidate":rejection==WorkspaceReferenceRejection::Duplicate?"Duplicate — excluded":"Outside — excluded");
            status->setFlags(Qt::ItemIsEnabled|Qt::ItemIsSelectable); points_->setItem(row,6,status);
        }
    } else details_->setText(QStringLiteral("%1 placements retained. %2 · Use explicit absolute coordinates or a measured world-axis offset. Nothing is inferred from previous board motion.")
        .arg(controller_.placements().size()).arg(relativeId_?QStringLiteral("Offset reference #%1").arg(*relativeId_):QStringLiteral("No offset reference selected")));
}
} // namespace micro_robot
