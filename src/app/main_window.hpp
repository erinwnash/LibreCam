#pragma once

#include <QByteArray>
#include <QColor>
#include <QImage>
#include <QLabel>
#include <QList>
#include <QPoint>
#include <map>
#include <QMainWindow>
#include <QProgressBar>
#include <QSlider>
#include <QString>
#include <atomic>
#include <chrono>
#include <functional>
#include <librecam/version.hpp>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <string>
#include <thread>

#include "error_panel.hpp"
#include "librecam/report/flight_recorder.hpp"
#include "shortcut_settings.hpp"
#include "world_panel.hpp"
#include <utility>
#include <vector>

#include "command_palette.hpp"
#include "distortion_panel.hpp"
#include "export_panel.hpp"
#include "frame_prefetcher.hpp"
#include "group_timeline.hpp"
#include "plate_view.hpp"
#include "romav2_bridge.hpp"
#include "quality_strip.hpp"
#include "solve_panel.hpp"
#include "workflow_panel.hpp"
#include "librecam/clip_metadata.hpp"
#include "playback/frame_store.hpp"
#include "playback/undistort_cache.hpp"
#include "scene_view.hpp"
#include "session/session.hpp"
#include "track_panel.hpp"
#include "track_timeline.hpp"
#include "viewer/display_transform.hpp"

class QAction;
class QCloseEvent;
class QCheckBox;
class QComboBox;
class QDialog;
class QDockWidget;
class QVBoxLayout;
class QDoubleSpinBox;
class QMenu;
class QTabBar;
class QToolButton;
class QSpinBox;
class QTimer;
class QPlainTextEdit;
class QPushButton;
class QProgressDialog;
class QToolBar;
class QThread;

// Main window of the LibreCam desktop application (Qt6 Widgets).
//
// Open an image sequence, scrub it, track it, solve it, and see the tracks drawn on the plate. The
// work is done by librecam::Session (Qt-free, tested headless); this window only shows it. Track,
// solve and every other long step run on a worker thread, never block the UI thread, and can be
// cancelled (Esc); the session is read only while idle.
namespace LibreCam {

class CurveWindow;
class LensWindow;
class LiveServer;
class ScriptConsole;

class MainWindow : public QMainWindow {
  Q_OBJECT

 public:
  explicit MainWindow(QWidget* parent = nullptr);
  ~MainWindow() override;
  [[nodiscard]] QString title() const;

 protected:
  void closeEvent(QCloseEvent* event) override;
  /// Shift+arrows are tracking keys only (Shift+Left/Right step the selected points one frame): when no shortcut
  /// takes them they are swallowed, so no list or view ever extends a selection with them.
  bool eventFilter(QObject* watched, QEvent* event) override;

 public:

  /// Opens a sequence. False (and the reason in the status bar) on failure.
  /// `frameRange` keeps only frames first..last of the run (a slate or handles left out).
  /// `inputSpace`, when it names one of the colour spaces offered, is what the plate is read as;
  /// otherwise it is guessed from the file type.
  bool openSequence(const QString& spec, std::optional<std::pair<int, int>> frameRange = std::nullopt,
                    const QString& inputSpace = {}, bool keepProject = false);
  /// Opens a saved project and, when its footage can be found, the footage with it. False, with the
  /// reason in the status bar, when the project cannot be read.
  bool openProject(const QString& path);
  /// Changes which frames of the opened run are used, keeping the tracks. With `extend` the tracks
  /// are carried into the frames that were added. False, with the reason in the status bar, on failure.
  bool setFrameRange(int first, int last, bool extend);
  /// Carries every track into frames its results do not reach, as a step that can be cancelled.
  void extendTracks();
  /// Tracks, then solves. `finished` carries the outcome when both are done.
  void trackAndSolve();
  void trackOnly();
  /// Track (and solve) from the menu, T or the Track button: with no marquee or lasso region drawn, first asks
  /// whether to track with the built-in tracker or with RoMaV2. Scripted runs call trackOnly / trackAndSolve.
  void chooseAndTrack(bool solve);
  void solveOnly();
  void refineSolve(bool holdLensSetup = false);
  void objectGroupsDialog();
  void quickLook();
  /// Tracks the selected track again between its keys.
  void retrackSelected();
  void fillDeadFrames();
  /// Stops the running step at its next check; nothing it was doing is kept.
  void cancelStep();
  void showLastFrame() {
    m_slider->setValue(m_slider->maximum());
    showFrame(m_slider->maximum());
  }
  [[nodiscard]] const librecam::Session& session() const {
    return m_session;
  }
  [[nodiscard]] bool busy() const {
    return m_busy;
  }
  /// Loads a measured lens (calibration or lens profile file) as the starting point of the next
  /// solve. False, with the reason in the status bar, when it cannot be read.
  bool loadLensProfile(const QString& path);
  /// Exports the solved camera with the named exporter into `directory`.
  bool exportTo(const QString& exporterId, const QString& directory);
  void setUndistorted(bool on);
  /// Writes every frame of the plate with the lens removed into `directory`, as a step that can
  /// be cancelled. Needs a lens (solved or loaded).
  void writeUndistortedPlate(const QString& directory);
  /// Puts the lens back on a sequence rendered on the undistorted plate and writes it into
  /// `directory`, which must not be the render's own folder.
  void redistortRender(const QString& renderSpec, const QString& directory);
  [[nodiscard]] SceneView* sceneView() const {
    return m_scene;
  }

  /// Selects a track (0 picks the longest) and moves it by the nudge on the current frame, as the
  /// numpad would. For scripted runs and tests.
  bool selectTrack(int id);
  bool nudgeSelected(double dx, double dy);
  [[nodiscard]] int selectedTrackId() const {
    return m_tracks->selectedId();
  }
  [[nodiscard]] QString statusText() const {
    return m_statusLabel->text();
  }
  [[nodiscard]] PlateView* plateView() const {
    return m_view;
  }

 signals:
  /// A background step ended; `message` is what the status bar shows.
  void stepFinished(bool ok, const QString& message);
  void progressed(const QString& stage, double fraction);

 private:
  // The status bar line; messages that report a problem are also written to the console (stderr).
  void statusLine(const QString& text);
  struct JobResult {
    bool ok = true;
    QString message;
  };
  using Work = std::function<JobResult(const librecam::Session::Progress&)>;

  void showFrame(int frame);
  // Roto masks (main_window_roto.cpp).
  void buildMasksMenu();
  void buildDeformMenu(QMenu* parent);
  void buildMocapMenu(QMenu* parent);
  void loadMocap();
  void quickAlignMocap();
  void bindMocapJoint();
  void alignMocap();
  void exportMocap();
  void refreshMocap(int frame);
  void exportDepthSurface();
  void applyScaleSource();
  void refreshScanOverlay(int frame);
  void checkAgainstScan();
  void solveWithScan();
  QAction* m_scanOverlayAction = nullptr;
  void refreshRigOverlay(int frame);
  void refineMocap();
  void importMocapKeypoints();
  QString mocapSummary(const librecam::MocapAlignment& alignment);
  void solveDeformingGroup();
  void loadRig();
  std::optional<int> pickJoint(const QString& title);
  void bindToJoint();
  void keyJoint();
  void fitRig();
  void refreshRoto();
  [[nodiscard]] std::optional<librecam::RotoShape> pickedMask();
  void editMask(const std::function<bool(librecam::RotoShape&)>& change, const QString& done);
  void trackMask(int direction);
  void openShortcutSettings();
  void openWorldPanel();
  void openErrorPanel();
  /// The camera path as curves, with the error per frame; edits are applied to the camera from there.
  void openCurveWindow();
  /// Lens distortion by grid, lines or handles, drawn on the plate.
  void openLensWindow();
  /// Writes every solved frame with the proxies and the ground grid drawn through the camera.
  void writePreviewDialog();
  /// Writes the plate stabilised on the smoothed camera path.
  void writeStabilisedDialog();
  void writeStMapsDialog();
  /// The overscan set in the Export tab, resolved against the plate (pixels on each side), and as exporter settings.
  [[nodiscard]] librecam::Result<librecam::Overscan> overscanMargins() const;
  [[nodiscard]] nlohmann::json overscanSettings() const;
  /// Writes 2D tracks (what 0..5) or 3D points (6..) into `dir`; the Export tab and File > Export use it.
  void exportTracks(const QString& dir, int what, int coordinates, bool selectedOnly, bool includeLost, bool workRange);
  /// The camera as the solve has it: angles, aspect, centre, lens terms, and where each came from.
  void cameraDetailsDialog();
  void openScriptConsole();
  void fillScriptsMenu();
  /// Search the lens and camera database; a camera's sensor size goes to the Solve panel.
  void databaseDialog();
  /// Ellipsoids in the 3D view when View > Uncertainty ellipses is on.
  void updateUncertainty3D();
  void syncShortLabels();  ///< Tracking-bar button labels follow changed keys.
  void stepTrack(bool forward);  ///< Follows the selected points one frame and goes there.
  /// `withOverscan`: an undistorted frame with the project's overscan around it (else the plate's own frame).
  QImage plateImage(int frame, bool undistorted, QString* problem, bool withOverscan = false);
  /// The project's overscan shown on the Distortion page (with the sizes it gives) and, locked, in Export.
  void refreshOverscan();
  /// (Re)starts the background cache for the current colour settings; off while the undistorted
  /// picture is shown, which is not cached.
  void startPrefetch();
  void updateCacheLabel();
  /// Looks at the frames as they reach the cache: a plate whose brightness flickers from frame to
  /// frame is recommended robust matching (and it is switched on, unless the person already chose).
  void assessShot();
  /// The session's tracking options from the panel's boxes and the saved ones.
  void applyTrackingOptions();
  /// Looks for frames a tracker lost or tracked badly where the solved camera says the point is.
  void retrackWithCamera();
  /// Shows the selected tracker's pattern and search boxes on the plate, or none.
  void refreshRegions();
  /// Changes how the selected tracker finds its feature, while it is being worked with.
  void setSelectedMode(librecam::TrackerMode mode);
  /// Re-locks the selected tracker onto its feature on the current frame and keys it there.
  void grabSelected();
  /// Ticks the mode menu to the selected tracker's mode.
  void syncModeActions();
  /// Play or pause. Playback waits for a frame the cache has not got ready yet, up to a moment, so
  /// what is cached plays at full speed and the rest as fast as it can be made.
  void relinkFootage();
  /// The sensor size (and a starting focal length) from a clip's own camera metadata, put in the Solve panel; says what.
  QString applyClipCamera(const librecam::ClipCameraMetadata& clip);
  void readClipCamera();  ///< File > Read Camera from Original Clip  ///< Point the project at its footage again after the files moved
  void markCoplanar();   ///< The selected points as one coplanar group
  void clearCoplanar();
  void togglePlay(int direction = 1);  ///< Play that way; the same way again pauses, the other turns round
  void stopPlay();
  void showPlaying(int direction);  ///< Check the button of the way it plays (0: neither)
  void playTick();
  /// Sets or clears the work range (in and out frames) that tracking is limited to.
  void applyWorkRange();
  /// The in and out boxes of the tracking bar follow the work range.
  void syncRangeSpins();
  /// What the tracker looks at: the normal picture, or the alternative picked in Tracker > Tracking
  /// image (a channel, a band-pass, edges), flipped on and off with F.
  void applyTrackingImage();
  /// The menu, the panel, the bar and F all show the same choice.
  void syncImageUi();
  /// A marquee or lasso was drawn: select the markers inside it, or limit auto-track to it.
  void onShapeDrawn(PlateTool tool, const std::vector<QPointF>& outline, bool additive);
  /// Region marquee/lasso click: outside every auto-track region it clears them.
  void onRegionToolClicked(double x, double y);
  void clearAutotrackRegions();
  /// Changes the scene units, asking whether the world is converted (real sizes kept) or only renamed.
  void changeUnits(const QString& unit);
  /// File > Project Settings: the scene units (and what else belongs to the project as a whole).
  void projectSettingsDialog();
  /// Shift+Up: adds the points within a radius of the selection's centre on this frame, the radius growing by
  /// a step each press (always far enough to take at least one more point).
  void growSelection();
  /// Shift+Down: drops the outermost ring of the selection each press, down to the point nearest the centre.
  void shrinkSelection();
  /// Grow/shrink keep one centre (plate pixels) and radius until the selection is changed some other way.
  std::optional<QPointF> m_growCenter;
  double m_growRadius = 0.0;
  bool m_growing = false;  ///< set while grow/shrink change the selection, so the centre is kept
  /// Removes every selected tracker (a marquee or lasso selection), or the picked one.
  void deleteSelected();
  /// The features auto-track would start inside the drawn region, shown on the region's frame so
  /// some can be picked and taken out before tracking.
  void refreshCandidates();
  /// Shows the candidates only while the playhead is on the region's frame.
  void showCandidates(int frame);
  /// The auto-track settings from the target point count, spacing and sensitivity, for the size of
  /// the open sequence.
  void applyAutotrackSettings();
  void showRegions();  ///< Draw the auto-track regions after the first
  /// The dialog for the target number of points, their spacing and sensitivity, with a live preview
  /// of where features would be placed on the current frame.
  void autotrackDialog();
  void updateAutotrackPreview();
  void refreshPanels();
  void refreshHealth();
  void updateTimeline();
  void deleteTracker(int id);
  /// After a solve, deleting points needs a yes: the camera was solved with them. True to go on.
  [[nodiscard]] bool confirmDelete(int count);
  /// `roma`: track with RoMaV2 (Session::track_dense) instead of the built-in tracker.
  void startStep(bool track, bool solve, std::optional<RomaV2Options> roma = std::nullopt);
  /// `modal`: the window is frozen behind a progress dialog with Cancel (a solve), instead of the status bar.
  /// `modal`: a progress window with Cancel holds the whole window while the job runs; `title` names it
  /// (empty: "Solving").
  void startJob(Work work, bool modal = false, const QString& title = {});
  void setBusy(bool busy);
  void liveTick();  ///< While a run works: show where its trackers are, on the video.
  /// The tracking bar under the display line: tools, tracking, range, tracking image and quality.
  void buildTrackingBar();
  /// The quality strip shows the selected tracker's last run (or the run in progress).
  void updateQualityStrip();
  /// A picture of a frame as shown: the plate through the colour pipeline, or what the tracker sees
  /// while "track on this image" is on. Safe from the background reader.
  struct AltView {
    bool on = false;
    double gain = 4.0;
    double offset = -1.0;  ///< 0 or more: shown as offset + value * gain (band-pass 0.5, edges 0); -1: through the colour pipeline.
  };
  [[nodiscard]] std::shared_ptr<const DisplayFrame> renderFrame(int frame, const DisplaySettings& settings,
                                                                const AltView& alt) const;
  [[nodiscard]] AltView altView() const;
  void openSequenceDialog();
  /// Frame range (and, when `loading`, colour space) chooser; false when cancelled.
  bool rangeDialog(const QString& spec, bool loading, std::pair<int, int>& range, QString& inputSpace,
                   bool* extend);
  void frameRangeDialog();
  /// The slider, timeline and cache follow the session's frame range after it changed.
  void rangeChanged();
  enum class EditKind { kDeleteKeys, kSwitchOff, kSwitchOn, kFill, kSplit };
  /// The frames picked in the timeline strip: delete the keys on them, switch them off or on, fill
  /// them from the keys, or split them off into a new point, for the selected points, as one undo step.
  void editPickedFrames(const std::vector<int>& frames, EditKind kind);
  // Whole-curve edits of the selected points (Point > Curves). Each is one undo step.
  void mergeSelected();
  void swapSelected();
  void shiftSelectedDialog();
  void splitSelectedFromHere();
  void fillSelected();
  void clearCurveSelected();
  void copyBoxesToKeys();
  /// Undo or redo one step of the trackers, then show the result.
  void undoOrRedo(bool redo);
  /// Writes the 2D tracks or the solved 3D points in a chosen format, convention and selection.
  void exportTracksDialog();
  /// Reads 2D tracks from a file as new points.
  void importTracksDialog();
  /// Track settings show one point's options or the auto-track and area options, by what is being done.
  void updateTrackContext();
  /// Moves the point markers to the next (or previous) pair of colours, so they can be made to stand out.
  void cycleMarkerColours(int step);
  int m_markerColours = 0;
  void openProjectDialog();
  void depthPassDialog();
  void depthAlignReport();
  void scaleSourcesDialog();
  void roughSceneFromDepth();
  /// The plate coloured by the depth pass when that is on and the pass has the frame; the plate itself otherwise.
  QImage depthOverlaid(const QImage& plate, int frame);
  /// Save writes over the project file already in use (asks for a name the first time), Save As asks
  /// for one, Save Next Version raises the version number in the name and writes that.
  void saveProject();
  void saveProjectDialog();
  void saveNextVersion();
  bool saveProjectTo(const QString& path);
  /// Hands the sensor and lens typed in the Solve panel to the session (kept with the project, used by exports).
  void pushCameraEntry();
  /// The Distortion page: its start and states go to the session (every solve's lens step uses them); the
  /// adjustment from the tracks runs as a job with its attempts shown; the check is the lens against the tracks.
  void pushDistortionSetup();
  /// `thorough`: the slow adjustment, in a window with Cancel that holds the rest of the window.
  void adjustDistortion(bool thorough = false);
  void checkDistortion();
  /// Refine with the Distortion page's lens setup: the world stays, Fixed terms are held.
  void refineWithLensSetup();
  void saveLensDialog();
  void loadLensDialog();
  void refreshDistortion();
  /// The session has work that is not in the project file (or there is no file yet).
  [[nodiscard]] bool hasUnsavedWork();
  /// Asks to save when there is unsaved work; false when the person cancels (or the save fails).
  [[nodiscard]] bool confirmLeave(const QString& what);
  void updateTitle();
  /// The session as it is now is what the project file holds.
  void markSaved();
  /// Every few seconds: writes the work into the project file in use when it changed.
  void autosaveTick();
  void autosaveSettingsDialog();
  void applyAutosaveInterval(int seconds);  ///< 0 or less stops it.
  /// The last 20 projects opened or saved, newest first, kept in the program's settings.
  void addRecent(const QString& path);
  void rebuildRecentMenu();
  void lensProfileDialog();
  void exportDialog();
  void writePlateDialog();
  void redistortDialog();
  void onMarkerMoved(int id, double x, double y);
  void onTrackSelected(int id);

  // Working with the selected points: the same operations are on keys, the Point menu and the
  // right-click menu.
  [[nodiscard]] std::vector<int> selection() const;
  /// Follows the selected points forward, backward or both ways from their keys, as a step that can
  /// be cancelled.
  void trackSelected(librecam::track::TrackDirection direction);
  /// Drops the keys and results after (or before) the current frame, which becomes a key to track on from.
  void clearSelectedRange(bool forward);
  /// Sets, or takes away, the end (or start) of the selected points on the current frame.
  void toggleSelectedBoundary(bool start);
  /// Switches the selected points off for the solve, or back on.
  void toggleSelectedActive();
  /// Switches frames of the selected points off or on for the solve:
  /// 0 this frame, 1 from this frame on, 2 up to this frame, 3 every frame back on.
  void setSelectedFrames(int which);
  /// Moves to the previous or next key of the selected point.
  void jumpToKey(bool next);
  /// A deactivation (or reactivation) key on the current frame: from here on the selected points are
  /// off (or on) in the solve, until a later key says otherwise.
  void setActiveKey(bool active);
  /// Switches the selected points back on for good: weight back, every frame on, not judged again.
  void acceptSelected();
  /// Which points the viewer and the list show (all, active, switched off, rejected, ...).
  void applyPointFilter();
  void addTrackerAt(double x, double y);
  /// The right-click menu: `hit` is the point under the cursor (-1 none), `image` the spot clicked.
  void showPointMenu(const QPoint& global, int hit, std::optional<QPointF> image);
  void onSelectionChanged(const QList<int>& ids);
  /// Motion paths of the selected (or all) points around `frame`.
  void updatePaths(int frame);
  void updatePointActions();
  void stepFrames(int delta);

  // The workspaces (Track, Solve, Refine, Export) are views of the same session: each shows the docks
  // that belong to it and brings the right panel to the front.
  void applyWorkspace(int workspace);
  /// Tracking (adding points, tracking, editing keys and boxes) belongs to the Track workspace. Solve and
  /// Refine look at the result: the 3D points, test geometry, and each point's activation and weight.
  [[nodiscard]] bool trackingAllowed() const noexcept { return m_workspace == 0; }
  void refreshToolAvailability();
  // QC: quick proxy geometry, which way is up, and the look of the ground and the proxies.
  void buildQcBar();
  void addProxy(const QString& kind);
  void importProxy();
  void refreshProxyList();
  /// The selected proxy as the 3D view's manipulator handles it (base, turn, size); nothing when none is selected.
  [[nodiscard]] std::optional<librecam::ManipState> proxyManipState() const;
  /// A manipulator drag applied to the selected proxy (only the drawing follows until `finished`).
  void applyManipulator(const librecam::ManipState& state, librecam::ManipMode mode, bool finished);
  /// The proxy picked in the QC bar's list; empty for None.
  [[nodiscard]] QString selectedProxy() const;
  /// The QC Camera view's motion paths, from the tracks, in the plate behind it.
  void updateScenePaths(int frame);
  /// Shows one channel (2 red, 3 green, 4 blue, 1 luma) or, pressed again, the full colour (0).
  void setViewChannel(int channel);
  /// Edit > Preferences: defaults for new projects (the overscan, so far).
  void openPreferences();
  void refresh3D();  ///< Hand the 3D view the scene again, keeping what is selected
 public:
  /// Show workspace 1..5 (Track, Solve, Distortion, QC, Export), for scripted runs.
  void showWorkspace(int number) { applyWorkspace(std::clamp(number, 1, 5) - 1); }
  /// Help > Report a Problem (docs/report/README.md); with a crash trace of the last run when one is given.
  void reportProblem(const nlohmann::json& crash = nlohmann::json::object());
  /// On start: a crash trace the last run left is offered as a problem report, then removed.
  void offerCrashReport();
 private:
  /// Notes an event in the flight recorder (memory only; see librecam/report/flight_recorder.hpp).
  void note(std::string_view kind, const nlohmann::json& fields = nlohmann::json::object());
  /// The workflow steps, the solve summary and the export button follow the session.
  void updateWorkflow();
  void updateSolveSummary();
  [[nodiscard]] static librecam::PipelineOptions pipelineOptionsFor(const SolveChoices& choices);
  void compareSolve(int index);
  void restoreSolve(int index);
  void openCommandSearch();
  void saveLayoutAs();
  void loadLayout(const QString& name);
  void changeTrackingImage(int kind);
  /// Switches off the tracks that move by themselves (people, cars), as a step that can be cancelled.
  void findMovingObjects();
  /// Chooses the occluding matte sequence, or clears the one in use.
  void chooseMatte();
  /// The tracks panel follows the tracks: groups, how many are alive per frame, what is hidden.
  void updateGroups(const std::vector<librecam::TrackRow>& rows);
  /// Moves the selected tracks into a group: `groupId` 0 asks for a name and makes a new one, a
  /// negative id takes them out of any group.
  void assignGroup(int groupId);
  void selectGroup(int groupId, bool additive);
  void fillDisplayChoices();
  void displayChanged();
  [[nodiscard]] QString cancelledText() const;

  // What the window did lately, in memory only, for a problem report the user makes (docs/report/README.md).
  librecam::report::FlightRecorder m_recorder;
  librecam::Session m_session;
  DisplayPipeline m_display;
  DisplaySettings m_displaySettings;
  // Declared after the session and the display pipeline the worker uses, so it is destroyed first.
  FrameStore m_store{default_frame_budget()};
  /// Undistorted frames at the 3D view's size, for the Camera view (an eighth of memory at most).
  UndistortCache m_undistortCache{std::max<std::uint64_t>(physical_memory_bytes() / 8, std::uint64_t{512} << 20)};
  /// The undistorted frames for the Camera view, held in memory beside the plate's (m_store) and filled ahead of
  /// the playhead in the background, from the disk cache when it holds the frame, else warped from the plate.
  FrameStore m_undistortStore{std::max<std::uint64_t>(physical_memory_bytes() / 6, std::uint64_t{1} << 30)};
  std::string m_undistortLook;    ///< What m_undistortStore's frames are (lens, overscan, size, look)
  bool m_undistortRunning = false;  ///< Its prefetcher has a renderer
  /// What the Camera view's undistorted plate is made at: the plate, the overscan, the size shown.
  struct SceneUndistort {
    int plateW = 0;
    int plateH = 0;
    int outW = 0;
    int outH = 0;
    librecam::Overscan margins;
    std::string key;
  };
  [[nodiscard]] SceneUndistort sceneUndistort() const;
  /// Whether the Camera view is showing the undistorted plate (QC Undistort on, looking through the camera).
  [[nodiscard]] bool qcUndistortShown() const;
  /// Starts, follows or pauses the undistorted frames' prefetch for what the Camera view shows now.
  void syncUndistortPrefetch();
  std::string m_outlineKey;  ///< What the plate outline drawn in the Camera view was made for
  /// The undistorted plate for the 3D view's Camera view: from memory, else made (and kept) from the plate.
  QImage undistortedForScene(int frame, const QImage& plate);
  /// The disk cache as the Distortion panel and the settings have it, handed to the session.
  void applyDiskCache();
  void updateDiskCacheStatus();
  void fillDiskCache();
  void clearDiskCache();
  /// Stops a background disk cache fill and waits for its frames in flight (a second or so).
  void stopDiskFill();
  std::unique_ptr<FramePrefetcher> m_prefetch;
  std::unique_ptr<FramePrefetcher> m_undistortPrefetch;  ///< Fills m_undistortStore
  QLabel* m_cacheLabel = nullptr;
  QToolButton* m_clearCacheButton = nullptr;
  /// Set by Clear cache: caching waits for the next thing the user does instead of refilling at once.
  bool m_cachePaused = false;
  /// Text equal exactly for equal pictures of a frame: what the frame cache files its frames under.
  [[nodiscard]] std::string lookKey(bool undistorted) const;
  /// Asks, then empties the frame cache and the tracker's frames (only ever on the user's request).
  void clearCacheDialog();
  PlateView* m_view = nullptr;
  QSlider* m_slider = nullptr;
  GroupTimeline* m_timeline = nullptr;
  QLabel* m_statusLabel = nullptr;
  QProgressBar* m_progress = nullptr;
  QPushButton* m_cancelButton = nullptr;
  TrackPanel* m_tracks = nullptr;
  QPlainTextEdit* m_health = nullptr;
  SceneView* m_scene = nullptr;
  QComboBox* m_inputCombo = nullptr;
  QComboBox* m_displayCombo = nullptr;
  QComboBox* m_viewCombo = nullptr;
  QComboBox* m_channelCombo = nullptr;
  QDoubleSpinBox* m_exposure = nullptr;
  QTimer* m_playTimer = nullptr;
  QAction* m_playAction = nullptr;
  QAction* m_playBackAction = nullptr;
  int m_playStarted = 0;  ///< The button that started playing: +1 play, -1 play backwards, 0 stopped
  QComboBox* m_playMode = nullptr;  ///< loop / once / ping-pong
  QSpinBox* m_playSpeed = nullptr;  ///< percent of 24 frames a second
  int m_playDirection = 1;          ///< +1 forward, -1 back (ping-pong turns it)
  int m_boxMode = 0;  ///< tracking boxes drawn on the plate: 0 selected point, 1 all points, 2 none
  int m_playWait = 0;  // ticks spent waiting for the cache to deliver the next frame
  int m_in = -1;       // work range ends; -1 is the end of the sequence
  int m_out = -1;
  int m_altImage = 4;           // which alternative F switches to (see applyTrackingImage)
  bool m_altActive = false;     // the alternative is what the tracker sees now
  QAction* m_altToggle = nullptr;
  mutable std::mutex m_lumaMutex;
  mutable std::map<int, float> m_lumaOfFrame;  ///< Mean brightness of each frame as it was cached.
  bool m_robust = false;
  bool m_blurAware = false;
  bool m_bestPicture = false;
  QAction* m_recoverAction = nullptr;  ///< Re-track with the solved camera.
  bool m_robustChosen = false;  ///< The person set it: the assessment leaves it alone.
  std::vector<QPointF> m_candidates;  // where auto-track would start features inside the region
  std::set<int> m_candidateSel;        // the ones picked to be taken out
  std::set<int> m_selectedSet;  // a marquee or lasso selection (the picked track is separate)
  QAction* m_isolateAction = nullptr;
  std::set<QAction*> m_activationActions;
  QToolBar* m_trackingBar2 = nullptr;      ///< Range, picture and quality: tracking only
  QToolBar* m_qcBar = nullptr;             ///< Proxy and ground tools, shown in the QC workspace
  QComboBox* m_proxyCombo = nullptr;
  QDoubleSpinBox* m_proxySize = nullptr;
  QDoubleSpinBox* m_proxyW = nullptr;  ///< the selected proxy's size on each axis, scene units
  QDoubleSpinBox* m_proxyH = nullptr;
  QDoubleSpinBox* m_proxyD = nullptr;
  std::vector<QDoubleSpinBox*> m_unitBoxes;  ///< boxes that show a length: their suffix is the scene unit
  bool m_updatingProxy = false;  ///< Point actions that stay available outside the Track workspace.
  std::vector<QAction*> m_toolActions;  ///< The plate tools (select, add, marquee, lasso, regions), one group.
  QAction* m_modeActions[3] = {nullptr, nullptr, nullptr};  // pattern, blob, corner
  QAction* m_grabAction = nullptr;
  QAction* m_undistortAction = nullptr;
  QAction* m_trackAction = nullptr;
  QAction* m_solveAction = nullptr;
  QAction* m_refineAction = nullptr;
  QAction* m_refineBarAction = nullptr;  ///< "Refine Solve" beside Solve on the toolbar (Solve and Distortion pages)
  /// How the QC Camera view's plate maps plate pixels: undistorted or as shot, its overscan and scale.
  struct ScenePlateMap {
    bool valid = false;
    bool undistorted = false;
    double left = 0.0;
    double top = 0.0;
    double scale = 1.0;
  } m_scenePlateMap;
  QAction* m_runAction = nullptr;
  QAction* m_cancelAction = nullptr;
  QAction* m_retrackAction = nullptr;
  QAction* m_fillDeadAction = nullptr;  ///< Mend frames left dead between good ones, matched from both sides.
  QAction* m_extendAction = nullptr;
  QAction* m_movingAction = nullptr;
  QAction* m_rangeAction = nullptr;
  class ValueUndo* m_valueUndo = nullptr;  ///< Undo for parameter boxes; stops the wheel changing unclicked ones
  QAction* m_undoAction = nullptr;
  QAction* m_redoAction = nullptr;
  QMenu* m_curvesMenu = nullptr;
  QAction* m_namesAction = nullptr;
  QAction* m_depthAction = nullptr;        ///< View: colour the plate by the depth pass
  QAction* m_removeDepthAction = nullptr;
  QAction* m_depthCueAction = nullptr;     ///< Calc: use the depth pass as a weak cue in the solve
  QAction* m_proxiesAction = nullptr;
  QAction* m_uncertaintyAction = nullptr;
  QDockWidget* m_lensDock = nullptr;
  LensWindow* m_lensWindow = nullptr;
  ScriptConsole* m_scriptConsole = nullptr;
  QMenu* m_scriptsMenu = nullptr;
  /// The live connection (Scripts > Live Connection) for scripts and AI assistants; made when first turned on.
  LiveServer* m_live = nullptr;
  QAction* m_liveAction = nullptr;
  void toggleLive(bool on);
  void registerLiveMethods();  ///< main_window_live.cpp
  /// Scripts > ML Plugins (main_window_ml.cpp): run an installed landmarks plugin, take its points in as a proposal.
  void mlPluginsDialog();
  /// Calc > Align world to a set scan (main_window_scan.cpp).
  void scanAlignDialog();
  [[nodiscard]] static QString mlPluginsDirectory();
  /// Every menu command with its path ("File > Save"), menus that fill when opened filled first.
  [[nodiscard]] std::vector<std::pair<QString, QAction*>> liveMenuActions() const;
  QAction* m_writePlateAction = nullptr;
  QAction* m_redistortAction = nullptr;
  QAction* m_trackFwdAction = nullptr;
  QAction* m_trackBackAction = nullptr;
  QAction* m_clearFwdAction = nullptr;
  QAction* m_clearBackAction = nullptr;
  QAction* m_endAction = nullptr;
  QAction* m_startAction = nullptr;
  QAction* m_activeAction = nullptr;
  QAction* m_deactivateFromAction = nullptr;
  QAction* m_reactivateFromAction = nullptr;
  QAction* m_acceptAction = nullptr;
  QComboBox* m_filterCombo = nullptr;
  librecam::PointFilter m_pointFilter = librecam::PointFilter::kAll;
  QAction* m_deleteKeyAction = nullptr;
  QAction* m_frameActions[4] = {nullptr, nullptr, nullptr, nullptr};  // frames in the solve
  QAction* m_imageActions[8] = {};  // Tracker > Tracking image, by kind: luma, red, green, blue, band-pass, edges, Y, desaturated
  WorkflowPanel* m_workflow = nullptr;
  SolvePanel* m_solvePanel = nullptr;
  ExportPanel* m_exportPanel = nullptr;
  CommandPalette* m_palette = nullptr;
  QDockWidget* m_leftDock = nullptr;
  QDockWidget* m_tracksDock = nullptr;
  QDockWidget* m_solveDock = nullptr;
  QDockWidget* m_distortionDock = nullptr;
  DistortionPanel* m_distortionPanel = nullptr;
  QDockWidget* m_exportDock = nullptr;
  QDockWidget* m_curvesDock = nullptr;
  CurveWindow* m_curveWindow = nullptr;
  QDockWidget* m_sceneDock = nullptr;
  QWidget* m_centralWidget = nullptr;        ///< Holds the plate (or, in Refine, the 3D view) and the frame slider.
  QVBoxLayout* m_centralLayout = nullptr;
  QAction* m_projectedAction = nullptr;     ///< View: where the solve puts each point
  QDockWidget* m_timelineDock = nullptr;
  QLabel* m_frameLabel = nullptr;
  // Track groups: the tracks shown as named, coloured sets. Tracks you have not put in a group are
  // grouped by where they came from (auto-tracked, or placed by hand).
  struct GroupDef {
    int id = 0;
    QString name;
    QColor colour;
  };
  std::vector<GroupDef> m_groups;           // the groups you made
  std::map<int, int> m_groupOf;             // track id -> group id (built in: -1 auto, -2 by hand)
  std::set<int> m_hiddenPoints;             // points hidden one by one (Hide selected)
  std::set<int> m_hiddenGroups;             // groups whose eye is closed
  std::map<int, int> m_rowGroup;            // track id -> group id as last shown
  std::vector<librecam::TrackRow> m_lastRows;
  int m_nextGroup = 1;
  QTabBar* m_workspaceBar = nullptr;
  QLabel* m_infoLabel = nullptr;
  QMenu* m_layoutMenu = nullptr;
  QByteArray m_defaultLayout;
  int m_workspace = 0;
  QToolBar* m_trackingBar = nullptr;
  QualityStrip* m_quality = nullptr;
  QSpinBox* m_inSpin = nullptr;
  QSpinBox* m_outSpin = nullptr;
  QComboBox* m_barImage = nullptr;
  QTimer* m_imageTimer = nullptr;  ///< Waits for the level controls to rest before the picture is redone.
  QAction* m_deleteAction = nullptr;
  QAction* m_deselectAction = nullptr;
  QAction* m_followAction = nullptr;
  QAction* m_qcUndistortAction = nullptr;  ///< QC bar: the Camera view's plate undistorted (on) or as shot
  QString m_staleCachePrompted;  ///< The lens key the out-of-date cache prompt was shown for
  // The undistorted plate's disk cache, filled in the background: the rest of the program goes on meanwhile.
  std::thread m_diskFill;
  std::atomic<bool> m_diskFillCancel{false};
  bool m_diskFillRunning = false;
  int m_diskFillRun = 0;           ///< Which fill the queued progress belongs to
  std::string m_diskFillKey;       ///< The lens key it writes for
  int m_diskFillDone = 0;
  int m_diskFillTotal = 0;
  QLabel* m_diskFillLabel = nullptr;
  QToolButton* m_diskFillCancelButton = nullptr;
  librecam::app::ShortcutSettings m_shortcuts;
  librecam::app::WorldPanel* m_worldPanel = nullptr;
  librecam::app::ErrorPanel* m_errorPanel = nullptr;
  QAction* m_stepFwdAction = nullptr;
  QAction* m_stepBackAction = nullptr;
  QAction* m_watchAction = nullptr;  ///< Show a tracking run as it happens.
  QAction* m_groupsAction = nullptr;  ///< Show the coplanar groups' outlines (plate, QC and 3D views).
  QMenu* m_groupStyleMenu = nullptr;  ///< How they are drawn: a long press on Show groups, or the View menu.
  GroupStyle m_groupStyle;
  /// Gives a toolbar's Show groups button the style menu on a long press (a click still toggles them).
  void attachGroupStyleMenu(QToolBar* bar);
  QAction* m_coplanarTrackAction = nullptr;  ///< Mark the selection coplanar, on the tracking bar
  /// The coplanar groups to the plate and 3D views, drawn when Show groups is on.
  void pushGroups();
  /// Untrackable sections: start and end at the playhead, remove the one here, clear them all.
  void untrackableStart();
  void untrackableEnd();
  void untrackableRemove();
  void untrackableClear();
  void pushUntrackable();
  std::optional<int> m_untrackablePending;  ///< A section's start, marked, its end not yet
  QTimer* m_liveTimer = nullptr;
  QAction* m_pathsAction = nullptr;
  QAction* m_pathsAllAction = nullptr;
  QSpinBox* m_pathFrames = nullptr;  // frames of path each side of the current one; 0 is the whole shot
  QSpinBox* m_stepBox = nullptr;     // Left and Right jump this many frames
  std::vector<QAction*> m_pointActions;  // on only while a point is selected and nothing is running
  std::map<int, double> m_savedWeights;  // the weight a switched-off point had, to give back
  librecam::track::AutotrackSettings m_settings;
  int m_target = 100;          // points to keep alive (saved)
  double m_spacing = 0.0;      // minimum spacing in plate pixels; 0 is "from the image size" (saved)
  int m_topUpUnder = 0;        // auto-track adds features under this many points; 0 auto (saved)
  int m_minTrackLength = 5;    // shorter auto-track features are not kept (saved)
  int m_searchInterval = 1;    // frames between looks for new features (saved)
  double m_sensitivity = 0.5;  // 0..1 (saved)
  QTimer* m_previewTimer = nullptr;
  std::atomic<bool> m_cancel{false};
  QString m_projectPath;  ///< The project file in use; empty until it has been opened or saved.
  std::size_t m_savedFingerprint = 0;  ///< The session's save fingerprint when it was last saved or opened.
  bool m_backedUp = false;             ///< The file in use was copied to .bak before the first autosave over it.
  QTimer* m_autosaveTimer = nullptr;
  QMenu* m_recentMenu = nullptr;
  bool m_busy = false;
  bool m_modalJob = false;  ///< The running step froze the window behind m_modalDialog.
  QString m_modalTitle;     ///< What m_modalDialog is waiting for ("Solving", "Caching undistorted frames").
  int m_jobRun = 0;         ///< Which job the window and its delayed showing belong to
  /// When the stage shown began, and the last fraction: how long is left is worked out from them.
  std::chrono::steady_clock::time_point m_stageStarted;
  QString m_stageShown;
  double m_stageFraction = -1.0;
  QProgressDialog* m_modalDialog = nullptr;
  QThread* m_worker = nullptr;
};

}  // namespace LibreCam
