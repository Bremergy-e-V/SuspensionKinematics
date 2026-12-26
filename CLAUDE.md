# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## What this is

A native (Qt 6 / OpenGL 3.3) suspension-kinematics tool for Bremergy, on Linux and
Windows. It imports CAD geometry and a hardpoint workbook, shows both in a 3D
viewport, and lets the hardpoints be edited and written back. Bump/roll sweeps and
camber/toe plots are the intended next layer on top.

## Rule: One method, one job

Every method does exactly one thing at one level of abstraction.

### How to check
- Describe the method in one sentence without "and", "then", or "also".
  If you can't, it does more than one thing. Split it.
- All statements in the method sit at the same abstraction level.
  A method that orchestrates steps (traverse, decide, dispatch) must not
  also contain the low-level details of those steps (loops over raw data,
  index arithmetic, math). Extract the details into named helpers.
- The method name states exactly what it does. If the honest name needs
  "And" or is vaguer than the body (process, handle, doWork), the method
  is doing too much or is badly named.

### Typical splits
- Setup/validation vs. the actual work
- Traversal/control flow vs. per-element evaluation
- Deciding what to do vs. doing it
- Computing a value vs. converting/formatting it
  (e.g. distanceSquaredTo() and distanceTo() = sqrt(distanceSquaredTo()))

### Make implicit conventions explicit
- Magic checks become named predicates: `node.count > 0` -> `node.isLeaf()`
- Magic indices become named constants: `m_nodes[0]` -> `m_nodes[kRoot]`
- Anonymous tuples/pairs become small named structs
- Names carry units and semantics: `bestSq`, not `best`, for squared values

### Do NOT over-split
- One thing is not one line. A cohesive loop that is the method's single job
  stays together.
- Don't extract a helper if its name would just restate its one-line body.
- Don't split a tight algorithm (traversal, state machine, ISR) across
  many helpers so the reader has to jump around to follow the control flow.
  Split out the parts, keep the skeleton readable in one place.
- In hot paths: prefer `inline`/header-local helpers; don't introduce
  virtual calls, allocations, or copies just to split a method.

### When refactoring existing code
- Preserve behaviour exactly. Refactor and behaviour changes go in
  separate commits.
- Keep the public API stable unless told otherwise; new helpers are
  private or in an anonymous namespace.

## Build, test, run

```bash
cmake --preset linux-debug        # configure (first time only)
cmake --build --preset linux-debug
ctest --preset linux-debug
./start.sh                        # rebuild and launch; args pass through
SUSPKIN_PRESET=linux-release ./start.sh
```

Presets: `linux-debug`, `linux-release`, `windows-msvc`, `windows-ninja`.

Run one test binary, or one case inside it:

```bash
ctest --preset linux-debug -R project            # by test name
./build/linux-debug/tests/test_project           # the whole binary
./build/linux-debug/tests/test_project editsRoundTripThroughTheirFile
```

Headless verification, which is how a change to the renderer or to project
loading gets checked without a human at the window:

```bash
QT_QPA_PLATFORM=offscreen LIBGL_ALWAYS_SOFTWARE=1 \
  ./build/linux-debug/suspkin --screenshot /tmp/frame.png <project.suspkin>
```

`--import <file>` imports geometry or an `.xlsx` on startup (dispatched by
extension). Note that an import which produces warnings opens a modal dialog, so
`--import` plus `--screenshot` will hang under `offscreen`.

STL and XLSX fixtures are generated at configure time by `tools/make_test_*.py`
(stdlib only). STEP fixtures are committed, because making one needs Open CASCADE.
The blank workbook a new hardpoint table starts from is generated the same way,
by `tools/make_blank_hardpoints_xlsx.py`, but for the *application*: it is
embedded in `suspkin_core` as `:/templates/blank_hardpoints.xlsx`, so python3 is a
build dependency and not only a test one. Every timestamp in it is fixed, so the
bytes compiled in do not change from build to build.

## The rule that shapes everything: the project owns all state

The application is **never stateless**. It opens with a project chooser and always
has exactly one project open; there is no meaningful mode without one. **Anything
the user does must end up in the project** — imports, hardpoint edits, mirroring
rules, camera position, display mode, label visibility, selection, window geometry
and dock layout. If you add a feature that has any state at all, persisting it in
the project is part of that feature, not a follow-up.

The mechanics are already in place, so this costs almost nothing:

- `markDirty()` -- `AppContext`'s, the window's, the session's; one timer --
  starts a debounced timer (`kAutoSaveDelayMs`, in `ProjectSession`) whose
  `saveDue()` the window answers with `saveProject()`. Call it from anything that
  changes state.
- View state belongs to the feature it describes: each one fills in its share in
  `Feature::collectViewState()` and puts it back in `applyViewState()`. Add new
  fields to `ViewState` in `src/project/Project.h` and to the feature's two hooks.
  The window only walks the features, and they are asked in no particular order,
  so no feature's share may wait on another's.
- `ProjectSession::loading()` is set while a project is being opened, and
  `markDirty()` does nothing under it, so restoring a saved value does not read
  back as a change the user made.
- Saving also happens in `closeEvent()` and on `aboutToQuit`, so a run that ends
  without a window close (`--screenshot`, a session manager) still persists.

There is deliberately **no "unsaved document" dialog**. Nothing is unsaved, and
asking would imply otherwise.

## Project format

A project is a *directory*, not a file:

```
MyCar/
  project.suspkin      the manifest, JSON, read/written by src/project/Project.cpp
  geometry/            the imported STL/STEP, copied in
  hardpoints/
    <name>.xlsx        the imported workbook, copied in, kept as imported --
                       or hardpoints.xlsx, made here from the blank workbook
    edits.json         hardpoint changes not yet written into that workbook
  linkage/
    template.json      which parts join which hardpoints
  wheels/
    tyre.step          the tyre model, copied in (wheel.step in a project
                       made before a wheel meant tyre and rim together)
    rim.step           the rim model, copied in
```

Imported files are **copied into the project** (`Project::importAsset`) so a
project stays openable when the original moves or its share is unmounted. The
manifest keeps `importedFrom` for reference only — never load from it.

The one piece of state that cannot live in a project is the list of projects, in
`src/app/RecentProjects.*` (QSettings, paths only). The updater's two settings --
whether to check on startup, and which build the user said to stop asking about --
are in QSettings for the same reason: they are about this installation, not about
any project, and they have to outlive every project the user opens.

## Hardpoints: baseline, edits, workbook

This three-way split is the part most likely to be broken by a careless change:

- `HardpointDocument::baseline()` is the table **exactly as the workbook holds
  it**, read from the project's own copy on open.
- The live table is `HardpointModel::table()` — the baseline with the user's work
  applied.
- `diffHardpoints(baseline, current)` produces `HardpointEdits` (`changed`,
  `added`, `removed`, and `addedAfter` -- the name of the point above each added
  one), which is what `hardpoints/edits.json` stores. `applyHardpointEdits()` is
  its inverse and is how a project reopens where it was, rows in the order they
  were left in. An added point with no `after` is from an older edits file and
  goes at the end, where it always went.
- **A rename of a workbook point is a removal plus an addition.** The name is the
  key the workbook is written back through, so nothing special-cases it: the diff
  sees one name gone and one arrived, and the writer empties the old rows and
  appends the new ones. A point that exists only in `edits.json` renames as
  itself.

The workbook copy is **not** touched by editing. It changes only when the user asks:

- **Overwrite Workbook** rewrites the project's copy, then *re-reads it* so the
  baseline and the cell map are current. Skipping that re-read would append the
  new rows a second time on the next overwrite.
- **Export Workbook As** writes elsewhere (defaulting to `importedFrom`) and leaves
  the edits pending.

`writeHardpointsXlsx()` splices bytes rather than reserialising XML: cells that
exist are patched in place, points that do not exist in the workbook (what
Add Point and the generators produce) are appended as new rows before `</sheetData>`,
points the workbook has and the table does not have their **name and value cells
emptied** -- never the whole `<row>`, which would take a unit or a note in the
next column with it -- and every other ZIP member is copied through with its
original compressed data. That is what keeps number formats, other sheets, charts
and vendor parts intact. Untouched coordinates are written back with the exact
text the file already held. `XlsxHardpointSource::lastRow` is the last `<row>`
the sheet has an element for, not the last with a value: a formatted empty row, or
a deleted point's emptied cells, is still a row an appended one must not collide
with.

**A project can hold points without an imported workbook.** Hardpoints > New
Hardpoint Table and Generate from Design both go through
`Project::createHardpointWorkbook()`, which writes the blank resource workbook
filled with the points (`writeNewHardpointsXlsx()`, the ordinary append path
over a hand-built `blankHardpointSource()`), and the window then **reads it back**
as the baseline, exactly as Overwrite Workbook does. Never read the blank one
first: `readHardpointsXlsx()` refuses a sheet with no points in it, which is why
there has to be at least one point before there is a workbook -- and why
Overwrite Workbook refuses a table with every point deleted.

Mirroring itself is pure and testable: `src/model/HardpointMirror.*`. A `MirrorSpec`
(axis, naming rule, affix or find/replace) is stored in the project; it names the
far side the template resolves through `mirroredName()`.

**The far side is worked out, never kept.** Since 2026-10-16 there is no Mirror
command: `HardpointDocument::completeMirrors()` runs at the top of every
`syncTableToViewport()` -- before the viewport takes the rows, because ghosts are
rows the parts index -- and gives every off-plane point that is not a mirror, has
a free mirrored name and no point already at its reflection a ghost
(`missingMirrors()`), and puts every ghost back on its reflection. The last
condition is what leaves a workbook that lists both sides alone. Ghosts are then
kept out of everything the user reads or writes: the dock filters them
(`NearSideFilter`), `pendingEdits()` and every workbook write go through
`withoutGhosts()` -- an older workbook's `_M` rows are emptied on the next
overwrite -- the previews of Generate, Rocker and Pushrod skip `mirrored`
changes, and the viewport labels a ghost with its source's name. Hardpoints >
Show Mirrored Side (`Ctrl+M`, `ViewState::mirroredSideVisible`) hides them in the
viewport -- markers, labels, picking, segments and wheels on them -- and nothing
else: they are still solved.

## Hardpoints: what each point is *for*

Beside its coordinates, each point carries a `HardpointConfig`
(`src/model/HardpointConfig.*`): a `PointType` -- the solver constraint -- the two
bodies that meet there, and a bushing index. **This is what a corner is solved
from** (see "The solve: a graph of bodies and joints"). It is edited in one place,
the Settings tab of Linkage > Template Editor; the hardpoint dock shows names and
coordinates only, its configuration columns hidden, with a warning still the dot
by the name.

- The types: `ToBody` (fixed to the chassis), `Solved` (a ball joint: Part 1 and
  Part 2 meet there and may turn), `Welded` ("Solved, rigid": they meet and turn
  as one -- a pushrod bolted to a damper's shaft), `Dependent` (rides Part 1; with
  Part 2 named as well, the two are bolted together there, which is how the
  wheel rides its upright) and `ContactPatch` (under the wheel on Part 1,
  computed at every pose). The string `solved` is the ball joint it always was.

- It is stored **by name** in the manifest, under `hardpoints.config`. Not in the
  workbook, which has nowhere to put it, and not in `edits.json`, where it would
  read as a coordinate change the user never made. By name and not by row because
  mirroring appends rows and a reimported workbook may be in a different order.
- The bodies a Part column may name come from the project's own linkage template
  (`bodyCatalog()`), so a project describing a different car offers that car's
  bodies. The ground body is a fixed, untranslated string: it is written into
  project files.
- `inferHardpointConfig()` fills a table in from the template -- types from the
  `mechanism` block, bodies from the parts the template actually draws through
  each point -- so the configuration and the linkage cannot disagree about what a
  corner is made of. On a solved joint, Part 1 is the member the point belongs to
  (the body it shares with the far end of its own link) and Part 2 is what that
  member is attached to, so a tie rod end reads "tie rod, upright" rather than
  whichever way round the template happened to list its parts.
- `fillMissingConfig()` never touches an entry that already exists, *including an
  empty one*: that is how "the user cleared this row" is told apart from "nobody
  has got to it yet".
- `validateHardpointConfig()` is pure and lives in the core. `HardpointModel::setData()`
  refuses an **error** before the store changes and reports it through
  `editRejected()`; a **warning** is stored and shown as a dot on the row, because
  half-finished is the normal state of a table on its way somewhere. Anything
  inference produces has to pass without a warning -- there is a test that says so.
- The configuration of a mirrored point is its source's: the editor writes it
  across on Apply (`TemplateDraft::configWithMirrors()`), so the far side is
  described by the near side alone.

## The solve: a graph of bodies and joints

`src/model/MechanismGraph.*` says what one corner of one side is made of: the
bodies (rigid, or compressible -- a strut whose ends may close up) and, at every
point, which two meet and what the joint allows. `configGraph()` builds it from
the configuration, for the points `cornerPointNames()` gives that corner (its
per-corner parts' chains and its mechanism roles); `roleGraph()` builds the one
the mechanism block implies on its own. `src/model/GraphSolver.*` solves it.

- **Compiling** does the bookkeeping once: bodies welded together (or both
  naming a `Dependent` point) become one group; a group touched by exactly two
  plain joints is a two-force link and becomes a length between them; a body
  welded to a strut keeps the strut's far end on its own line (`Collinear`).
- **Solving** is Gauss-Newton on each group's motion -- a turn about its posed
  centroid, scaled to millimetres, and a shift -- with the lower wishbone's
  motion given (the arm angle, the one free variable) and the rack moving its
  chassis point. It starts from the last pose (`CornerPose::graphState`), which
  is what keeps it on the branch the suspension is on, and takes **one step more
  once the joints hold**: without that polish the answer depended, in the last
  digits, on which bodies were in the solve.
- `CornerSolver` is what everything else still talks to. It solves through the
  graph and measures off the joints the roles name, exactly as before; `bind()`
  without a graph uses `roleGraph()`, so every caller that never had a
  configuration sees the corner it always did.
- **The closed-form solve is kept**, unchanged, as `tests/support/ReferenceCorner.*`,
  and `test_graph_solver` holds the new one to it to 1e-9 through bump, roll and
  steer, with and without stated angles, a bar bearing, an unsteered axle and a
  lower-arm pushrod -- and holds the built-in template's inferred configuration
  to the same. Anything that changes the solve has to keep that test green.
- `AxleSolver::build()` takes a `LinkageDescription` (the template and the
  configuration) and solves each side from it. A side whose settings do not
  make a corner that moves as one -- `GraphSolver::mobility()`: a point no moving
  body carries, a motion left free, a linkage locked solid -- says so in the
  axle's warnings (`describeMobilityProblem()`) and is **solved from the roles
  instead**, so a half-finished table never loses the car. A configuration edit
  re-solves (`MainWindow`'s `configChanged` handler).
- Spin about a body's own line (a pushrod in line with its strut) is not counted
  as a free motion: it moves no point.
- Without a rocker, a damper is still measured: on the wishbone, or with a
  pushrod welded in line, its length is the distance between its two ends.

## The template editor

**Linkage > Template Editor** (`src/app/TemplateEditorDialog.*`,
`features/TemplateEditorFeature.cpp`) is Lotus's, in four tabs over a
`TemplateDraft` -- a copy of the template and a `HardpointModel` of its own over a
copy of the points and settings. Cancel throws the draft away; Apply and OK hand
it over as one undo step ("Edit template").

- **Parts** (`TemplatePartsTab`): label, kind, rigid or compressible. A part with
  nothing drawn is kept by the reader -- it is a body the settings can name
  before anything is connected to it. Relabelling renames the body in the
  draft's settings at once, and in the history on Apply.
- **Points** (`TemplatePointsTab`) and **Settings** (`TemplateSettingsTab`) are two
  views of the draft model through `NearSideProxy`: ghosts are never shown, and
  points on the right are hidden unless "Show the far side too" is on. The
  settings tab says what role the selected point plays and, per axle, whether
  what is described moves as one corner (`describeCornerMobility()`).
- **Graphics** (`TemplateGraphicsTab`): every chain of every part, with its part,
  line or pivot, closed, and points as `{corner}` patterns. A **pivot** is drawn
  even between two chassis points.
- Apply patches only what changed into the user's file -- `removeTemplatePart()`,
  `addTemplatePart()`, `setTemplatePart()` -- then sets the settings and captures
  them, then takes the points in: the order `restoreEditState()` keeps.
- Which tab was showing and whether the far side was are in `ViewState`.
- Edit Parts is gone; the editor is where parts are edited.

## Hardpoints: adding, deleting, renaming

- `HardpointModel::insertPoint()` and `removePoints()` go through
  `beginInsertRows`/`beginRemoveRows`, not a reset, so the panel's sort and filter
  proxy keeps its place. `renamePoint()` (also the Name column's `setData()`) is
  guarded by `hardpointNameProblem()` in the core -- empty, taken, padded with
  spaces the reader trims, or ending in `_x`/`_y`/`_z` -- and refuses through
  `editRejected()`. It moves the point's configuration and every `mirrorOf` that
  named it; the window moves the `WheelSpec` corner that named it.
- **Every add, delete and rename ends in `syncTableToViewport()`** (the half of
  `setHardpointTable()` after the model): parts are indices into the table, so
  skipping it draws them between the wrong points.
- **`HardpointDocument::captureConfig()` comes before that sync, not after.**
  Resolving the linkage again refills the model's configuration from the
  *project's* copy (`HardpointDocument::refreshConfig()`), so a rename or delete
  not yet folded into the project is silently undone by the refresh.
  `test_session` has a case for it.
- The selection is a list, in picking order: Ctrl+click in the viewport,
  Ctrl/Shift in the table (`ExtendedSelection`). `ViewState::selection` persists
  it next to `selectedHardpoint`, and an older manifest's single `selected` reads
  back as a selection of one. The name column is edited in the *frozen* view --
  `FrozenColumnView::edit()` forwards there, because an editor opened on the main
  view's name cell sits underneath the frozen overlay, out of sight.

## Moving a point in the viewport

A selected marker gets three arrows, and X, Y and Z open a field on one
coordinate. Both are only ways of reaching `HardpointModel::setData()` on a
coordinate column -- `PointEditController` (`src/app/`) is the one seam --
so a dragged point and a typed point produce the same `coordinateChanged()` and
the same edits file. Nothing new is persisted: the selection was already project
state and a drag is not.

- `src/render/MoveGizmo.*` is the gizmo, and it is in the **core**: laying the
  arrows out, hit-testing them and working out what a drag comes to are screen
  geometry over `Camera`, so `test_move_gizmo` checks them without a graphics
  context. Only the painting needs a `QPainter`, and the viewport hands it one.
- **A drag is solved where the pointer's ray pierces the arm's plane**, not as
  millimetres per pixel. The flat rate is a secant: under perspective an axis
  leaning away from the eye covers fewer pixels the further along it you get,
  and the point slides out from under the pointer. The plane holds the axis and
  faces the eye, and it is fixed in the layout **captured when the arrow is
  taken hold of** -- recomputed per pointer position it wobbles, and a sideways
  sweep of the mouse then walks the point along its own axis.
- **The viewport reports how far, not where to.** A marker is a `QVector3D` of
  floats and a hardpoint is three doubles; the window adds the distance to the
  table's own value. Sending a position back would round two coordinates the
  drag never touched, and that turns up in the user's workbook as an edit they
  did not make.
- **A mirrored point is a ghost.** A point with a `mirrorOf` whose source the
  table still has (`HardpointModel::isGhost()`) is its source's reflection
  across the project's mirror axis and nothing else: every move of the source
  -- cell, arrow, X/Y/Z, `movePoint()`, a rigid part -- rewrites it in the same
  edit, and it cannot be moved on its own. Its coordinate cells are not
  editable and are drawn in the palette's disabled text; its marker is dimmed
  and is never hovered, picked or selected (`ViewportWidget::setLockedPoints()`,
  synced with the grounded flags) -- the viewport is the only place a ghost
  shows, so its name reaches no command, status line or count. A hand edit a ghost carried from before is
  put back on the reflection by `completeMirrors()`. Deleting the source
  deletes its ghosts (`removePoints()`), and renaming it renames a ghost the
  mirror rule named, or the far side would stop resolving.
- The hub belongs to the marker under it (`kHubClearancePx`), or a selected
  point could never be clicked again: all three arms start there.
- **Editing is off while the mechanism is posed** (`setPointEditingEnabled()`,
  from `MainWindow::showPose()`): the markers are then where the solver put
  them, so a drag would write a design coordinate read off a simulated
  position.
- `evaluateExpression()` (`src/model/Expression.*`, core, tested) is what makes
  "type -0.5 on the end of what is there" work. It is in the field the keys
  open, in the table's coordinate cells and in the Add Point dialog, through
  `ExpressionSpinBox` -- one grammar, so arithmetic means the same everywhere.
  Half-typed input is Intermediate, never Invalid, or the field refuses the
  keystroke before the second operand.

## Undo and redo

`EditHistory` (`src/model/EditHistory.*`, core, tested) keeps **whole states**,
not inverse edits: an `EditState` is the table, the configuration and the static
angles. An edit's side effects -- a rename moving configuration and provenance, a
delete taking both, Generate writing angles -- are what an inverse misses, and a
state cannot be put back the wrong way round. Names and configuration are
implicitly shared between states, so a step costs one copy of the rows.

- **Every edit of the points ends in `ProjectSession::recordEdit(label)`**,
  after the project holds it. The model's `coordinateChanged`, `configChanged`
  and `pointRenamed` handlers are three of them -- which is why the table cell,
  the arrows and the X/Y/Z field need nothing of their own -- and Add, Delete,
  Mirror, Generate and Static Camber and Toe call it directly. A new command
  that changes anything in `EditState` has to call it too, or the next undo of
  anything puts its change back.
- **Everything in `EditState` changes only through a recorded step.** That is
  the invariant the whole thing rests on, and it is why the static angles are a
  step of their own: Generate writes them, so they are in the state, so the
  dialog that sets them has to record. The design targets and the mirror rule are
  *not* in the state, because both are saved even when the dialog changes no
  point.
- `ProjectSession::restartHistory()` is for points that came from somewhere new: a
  project opened (at the end of `MainWindow::openProjectContents()`, after
  inference has filled the configuration in), a workbook imported, a table made
  from nothing (`adoptNewWorkbook()` in `SharedCommands.h`), the hardpoints
  removed. Those copy or delete files,
  which no step can put back.
- `MainWindow::restoreEditState()` is the one way a state goes in, and it keeps
  the ordering rule from "adding, deleting, renaming": `captureConfig()` before
  `syncTableToViewport()`, or the refill from the project's copy takes the step
  back again. Anything that changes how a table is taken in has to change here
  as well.
- **Things outside the state that name a point or a body are kept in step, not
  snapshotted.** The wheels follow renames through `renamedPoints()` -- undo and
  redo move one step at a time, and in one step a row at the same place and
  coordinates under another name is a rename. A part relabelled in the template
  renames its body in every state (`EditHistory::renameBody()`), because that is
  not an edit of the points and every state describes the same part. Putting the
  wheel names *in* the state looks simpler and is wrong: the wheel dialog changes
  them without a step, and the next undo would take its choice back.
- The commands are `src/app/features/EditFeature.cpp`, reaching the history
  through `AppContext::session().history()` and `restoreEditState()`. Their
  names follow the history through `CommandSpec::textWhen` -- "Undo Move
  F_UCA_IF" in the tooltip -- while `iconText` keeps the ribbon label, and the
  button its width, the same.
- A step selects the points it touched (`touchedPoints()`), so the user sees
  what came back; one that touched nothing still there keeps the selection.
- Delete Point no longer asks first. It did only because there was no undo.
- `Ctrl+Z` in an open editor -- a table cell, the X/Y/Z field -- is that
  editor's own undo: `QLineEdit` takes the shortcut before the window does.
  Checked against the real window; an offscreen check of it needs the window
  *active*, or shortcuts are dead and it passes for the wrong reason.
- The history is not saved. Where the session ended up is in the project
  already; how it got there is not state anybody reopens a project to find.

## Generating a corner from design targets

`src/model/HardpointGenerator.*` is section 3 of
`docs/HARDPOINT_GENERATOR_PLAN.md`: vehicle targets (`DesignParameters`, stored in
the manifest under `design`) in, roles out. Pure and in the core.

**It builds a double wishbone corner and nothing else** -- the wishbones, the
upright, the steering. The pushrod, the rocker, the damper and the anti-roll bar
are packaging, not a consequence of the targets, and they were taken out on
2026-10-10: the rocker is a part of its own (see "The rocker as a part"), the
pushrod's outer end and the bar are placed by hand. That is also what keeps the
generator working whatever else a template describes, as long as the corner is
a double wishbone. Do not put them back in.

- **It produces roles, never names.** `bindGeneratedCorner()` names them through
  the project's own `MechanismTemplate`, and a role the template does not name is
  not written. `planDesign()` does the rest: every axle asked for, the far side
  through the project's `MirrorSpec`, and a `DesignChange` per point -- added,
  moved by how much, and whether that overwrites the user's own edit (it differs
  from the baseline and is not simply the mirror of its source).
- The contact patch comes from the solver's own `contactPatchFor()` and
  `tireRadiusToGround()`, and `test_hardpoint_generator` feeds generated corners
  back through `CornerSolver`: camber, toe, caster, kingpin, scrub and trail come
  back to 1e-9. Keep it that way -- the generator and the solver are inverses.
- **So is the roll centre**, because both take the front-view instant centre
  the RCVD way: the line the two wishbone *planes* share (each through its pivot
  axis and its ball joint), pierced by the transverse plane through the wheel
  centre -- `planesCrossing()` in `CornerSolver::measure()`. Do not go back to
  drawing each arm from its pivot to its ball joint and flattening that: it
  ignores a caster's worth of fore-aft offset, and on an inclined pivot axis it
  read a real car's front roll centre as 6.3 mm where its workbook said 10.
- **The side view is an anti and a height, per axle**: the anti-dive or anti-lift
  is the slope of the line from the contact patch (`climbFromAnti()`),
  `AxleDesign::pitchCentreHeight` is how high the side-view instant centre is on
  it, and the swing arm's length follows and is only shown. It used to be typed;
  a manifest's `sideViewSwingArm` is read as the height it reached
  (`readSwingArmAsHeight()`). The *car's* pitch centre is where the two axles'
  lines cross, which the antis alone decide (`pitchCentreFromAntis()`): the
  dialog shows it, and with both heights set to its height the two centres meet
  there. A level line (no anti, or no braking) reaches no height and says so. The
  generated centre lies in the *wheel centre's* longitudinal plane, where the
  solver reads it; in the patch's, a cambered wheel missed what was asked for.
- **Generation is one-shot.** The dialog previews; nothing moves until Generate.
  The targets are saved even on Cancel -- they are the user's work -- but
  changing one never re-positions a point by itself.
- It writes each generated axle's steering into the template, and only when that
  changes what the corner already means; a template that said nothing gets the
  other corners stated as steered, so they keep the steering they always had.
- The coplanarity advice is advice. It is shown and put on the status bar, never
  applied. With both pivot lines at one distance from the centreline the four
  pivots are already in one plane, and there is no advice to give.
- A generated axle that has **stated static angles** gets the camber and toe it
  was generated with written over them, before the points go in. Otherwise the
  stated angles would outrank the wheel axis just placed, and the scrub, trail
  and roll centre built off the generator's camber would come out wrong. An axle
  with none keeps reading its angles off the new points. The other way round,
  the dialog *opens* on the stated angles (`withStatedAngles()`), so it and
  Linkage > Camber and Toe never show two numbers for one angle.
- `planDesign()` names points through the table-aware `instantiateMechanism()`,
  so a workbook still on a point's former name gets that point moved, not a
  second one beside it. Folding named points into the table, mirroring them and
  saying what that does is `placeGeneratedPoints()`, which the rocker shares.
- `src/geom/MeshQuery.*` (a BVH, ray casting and unsigned distance) is what puts
  inboard pivots on the imported chassis. A ball joint already inside the
  geometry -- an upright in the model -- is detected and those pivots go on their
  lines with a warning. A ray that misses says so; nothing is invented. One that
  has crossed the centreline has missed: it went through an opening, and the far
  wall is not where that pivot goes. The pivot distances stay editable with a
  chassis, and their labels say that they are then for the legs that miss.

## The rocker as a part

**Linkage > Rocker** (`src/model/RockerDesign.*`, core, tested;
`src/app/RockerDialog.*`, `features/RockerFeature.cpp`) designs each corner's
rocker and damper from the 2025 car's chalk-board sketch: a pivot and an axis
(yaw, tilt), L1 to the pushrod and the angle that turns it from straight up, L2
to the damper's eye at an angle from L1, beta at the eye and Ld for the damper,
and an optional L3 for a drop link. Every arm lies in the plane square to the
axis, and every angle is positive turning *inboard*, so one set of numbers means
the same rocker on either side. The pushrod itself -- its length and alpha -- is
not set here: its outer end is on a wishbone and is placed by Linkage > Pushrod
and Damper (see below), or by hand.

**When the corner's pushrod says where along the car the rocker is**
(`RockerPlacement::Follows`, see below) the pivot's x is worked out
(`RockerHold::slideFor()`) and its field shows what it comes to. Everything else --
y, z, the axis, the shape -- is always set here: the pushrod has no say in it.

- **The axis turns the rocker as one body**: a rocker lying along the car with
  up straight up, turned by the yaw and then tilted (`frameOf()`). "Up", what
  L1's angle is measured from, tilts with the axis. Do not go back to
  projecting the world's up into the rocker's plane: that has no answer for a
  steep axis, which is why the tilt used to stop at 80 degrees and the arms
  swung half way round near it. Every axis has a frame now, upright included,
  and a test tilts it through 90 in half degrees.
- `RockerSketch` draws the rocker the dialog's numbers make, seen along its
  axis, with every length and angle marked where it is measured -- the
  chalk-board sketch, live. It draws the column last touched.
- The designs are stored in the manifest under `rockers`, one per corner. Their
  points go into the table through `planRockers()` -> `placeGeneratedPoints()`,
  previewed and one-shot like Generate, and as one undo step. The designs are
  *not* in `EditState`; like the generator's targets they are saved when the
  dialog is accepted.
- **A designed rocker is one rigid part.** `rockerGroups()` names, per corner
  and side, the pivot, its axis point, the ends of L1, L2 and L3 and *both* ends
  of the damper; `ProjectSession::applyRockerGroups()` hands them to
  `HardpointModel::setRigidGroups()` on every resolve. Moving any of them -- a
  cell, an arrow, the X/Y/Z field, `movePoint()` -- moves all of them by the
  same amount, still as one `coordinateChanged()` and one step. Rotating it is
  the L1 angle in the dialog.
- The table is where a moved rocker's position lives. The dialog starts a
  designed corner from `followTable()` (the stored shape, the pivot where the
  table has it now), and an undesigned one from `measureRocker()`, which reads
  an existing hand-placed rocker back as a design -- so ticking it does not
  first throw it somewhere else. Placing what was read back moves nothing; a
  test says so.

## The pushrod and the damper

**Linkage > Pushrod and Damper** (`src/model/PushrodDesign.*`, core, tested;
`src/app/PushrodDialog.*`, `features/PushrodFeature.cpp`) says, per corner, how
the spring is worked and lays its ends out:

- **The ideal inboard end is square to the wishbone's pivot axis**
  (`swingPlaneOf()`): in the plane the wishbone swings its pickup through, which
  stands square on the wishbone's own plane. That is as square as a pushrod
  reaching the chassis can be -- square to the wishbone's plane in every
  direction, it would stand straight up beside the wheel -- and it leaves the
  height open, which the user gives. The chassis is found by a ray cast inboard
  in that plane at that height (`MeshQuery::castRay()`), stood off by the
  clearance -- or, with no chassis, the end is put at the distance from the
  centreline given -- as it is, with a warning, when the ray misses the chassis
  (a chassis end under the floor).
- **`inboardShift` is measured from there** (x forward, y *inboard*, z up). x and
  z move the ray, so the end keeps its clearance off the chassis; y is added
  after. With a rocker only x counts. With a custom outer end the plane goes
  through *that* end, so moving it fore or aft takes the ideal inner end along.
- **Rocker**: the inboard end is the rocker's pushrod arm. `Follows` slides the
  rocker along the car as it is, damper and drop link included, until that end is
  in the swing plane (`rockerHoldOf()`, `slideRocker()`); it never touches its y,
  z or axis and never looks at the chassis. A first version put the rocker on the
  chassis at a height and could turn its axis square to the pushrod
  (`followsSquare`, which reads back as `Follows`): that left nothing to place the
  rocker by, and threw a flat-lying one on its side. Do not bring it back.
  `Stays` leaves the rocker alone, and is what a manifest without the `rocker`
  key reads as. The points moved get the settings the template implies.
- **In line**: the pushrod bolted to the damper's shaft. The pushrod's outer end
  goes on the line from the ball joint to the chassis end, the offset inboard of
  the ball joint in y, and the damper's eye a damper's length from the chassis
  end on that line.
  The pushrod's inner end and the damper's outer end are **two coincident
  points**, so the built-in template's pushrod and damper chains draw it with
  no new parts; the eye is `Welded` pushrod/damper, the inner end `Dependent`.
  They are one rigid group (`pushrodGroups()`, beside `rockerGroups()` in
  `ProjectSession::applyRigidGroups()`): dragged apart, the pushrod is free to
  spin about its own line and the corner falls back to the roles.
- The outer end can instead be put at a **custom offset** from the ball joint
  (`customOutboard`, `outboardShift`: x forward, y *inboard*, z up), for a
  pushrod that is not to point at the ball joint.
- **Damper only**: the damper's outer end on that line, on the wishbone.
- Every point it places gets its settings written too (both sides), because the
  settings are what the corner is solved from. A layout without a rocker takes
  the rocker's pivot and axis point out of the table (and the pushrod, for
  damper-only), makes the parts that draw them optional in the template, drops
  that corner's rocker design, and leaves a bar that hung on the rocker in the
  table but `Unassigned`, with a warning -- it has nothing to hang on.
- The designs are in the manifest under `pushrods`. Previewed, one-shot and one
  undo step ("Place pushrod"), like Generate and Rocker.

## Distance to the chassis

**C** over the viewport (or Hardpoints > Distance to Chassis, which asks the
viewport the same thing) opens a field on the selected point holding its
distance to the imported chassis now. Typing a distance shows the marker
there; dragging an arrow then slides the point along the chassis at that
distance -- previewed every step, put into the table at each release -- until
**Enter**. Escape leaves; the marker goes back to where the table has it, and
whatever a drag already put in stays, one undo step each.

- `PointEditController` does it, beside the arrows and the X/Y/Z field;
  `ChassisDistanceEntry` is the field. Unlike the X/Y/Z field it does **not**
  close when it loses focus: the viewport takes the click that grabs an
  arrow. Selecting another point lets go of the distance.
- A drag adds its distance to where the marker *was shown* when the arrow was
  taken (`m_distanceBase`), not to the table's position: after a typed
  distance the two differ, and the drag starts from the marker.
- `offsetFromChassis()` (`src/model/ChassisOffset.*`, core, tested) is the
  projection: square to the surface, repeated from where it lands until the
  distance holds, because the surface square under a point is not always square
  under where it ends up. A point lying on the surface is refused rather than
  given a side. Every move is `HardpointModel::movePoint()`, so a point of a
  rigid rocker takes the rocker with it and its ghosts follow.
- Nothing about it is saved: it is a gesture, like a drag.

The table itself (`src/app/HardpointPanel.*`, `HardpointModel.*`,
`HardpointDelegates.*`) draws its colours from the palette rather than carrying a
theme, freezes the number and name columns behind a second view of the same
model, and puts every chip and dropdown in a **delegate** rather than a widget in
a cell -- which is what keeps the view virtualised. A row is a fixed height for
the same reason. Do not reach for `setIndexWidget()` here.

## Parts: the linkage template

What is drawn between the hardpoints is data, not code. `linkage/template.json`
inside the project describes parts as chains of hardpoint names; the built-in one
is `resources/templates/double_wishbone_pushrod.json`, embedded in `suspkin_core`
as `:/templates/...` so the tests read the same bytes the application ships.

- `src/io/LinkageTemplate.*` reads and writes the file. `src/model/Linkage.*`
  resolves a template against a `HardpointTable` into a `Linkage` of parts, each
  a list of chains of **indices into that table** -- which is also the order the
  viewport holds its markers in, so `moveHardpoint()` keeps the parts attached
  without re-resolving.
- Because they are indices, `ViewportWidget::setHardpoints()` drops the linkage;
  whoever sets the points sets the parts again. That is
  `ProjectSession::resolveFromTable()`, and `syncTableToViewport()` calls it
  straight after `setHardpoints()` for exactly that reason -- the points first,
  the parts after, never the other way round.
- A template is written once per corner (`{corner}`) and for one side. The far
  side comes from the project's own `MirrorSpec` via `mirroredName()`, so a
  template never encodes a naming convention for left and right.
- A corner or a side with **no** points in the table is skipped silently: a
  workbook may hold one axle, or may not have been mirrored yet. Only a corner
  that partly resolves produces warnings. Do not "fix" that into warning about
  everything -- the noise buries the real misses.
- A part says `"compliance": "rigid"` or `"compressible"` only when it is not what
  its kind implies (a damper is compressible), and a chain `"style": "pivot"`
  only when it is one -- so a template that never mentions either reads back as
  it was. `setTemplatePart()` and `setTemplateMechanism()` patch the file the way
  the other edits do; an empty mechanism is written as `{}`, because no block at
  all reads back as the built-in one assumed.
- A chain may say `"corners": ["F"]`: it is drawn on those axles only (the
  Graphics tab's Axles column). One template draws every axle, and a car with a
  rocker at the rear and a strut at the front needs a line -- the pushrod
  straight to the damper -- that the other axle must not draw.
  `cornerPointNames()` honours it too, so the solve sees what is drawn.
- **A gap in a chain is not bridged.** A point the table lacks splits the chain
  there (`drawableRuns()`); a closed one keeps its wrap-around run as one line.
  Joining the neighbours drew members that do not exist.
- A part with `"perCorner": false` names its points literally and is drawn
  exactly once -- no `{corner}`, no mirror. That is what Linkage > New Part from
  Selection writes. It belongs to no corner, so the silence above does not cover
  it: a literal part that has lost a point says so.
- Linkage > New Part from Selection and the Template Editor edit the template through
  `addTemplatePart()`, `removeTemplatePart()` and `setTemplatePartLabel()`: text
  patches, each checked by parsing the result against what a rewrite would say,
  with the rewrite as the fallback -- the same safety net `setTemplateSteering()`
  has. A relabelled part renames its body in the configuration too
  (`renameBody()`), or every row naming it would turn red.
- A project without a template gets the built-in one written in on open
  (`LinkageDocument::installBuiltin()`), so it becomes an ordinary project file the
  user can edit. A template that fails to parse is *not* repaired by overwriting.
- **A point can be renamed without breaking a workbook.** `mechanism.formerNames`
  maps a name the template uses now to the one it used before, both with
  `{corner}` still in them. `resolvePointName()` is the one place it is applied:
  a name the table lacks, whose former name it has, is read as the former name,
  point by point, per corner and side. It is used by `buildLinkage()`, by
  `AxleSolver::build()` and by `inferHardpointConfig()` -- anything that binds
  names to a table goes through the `instantiateMechanism()` overload that
  takes the table, or an old workbook draws but does not solve. A point missing
  under both names is reported under the new one.
- **The anti-roll bar** is `mechanism.antiRollBar`: `dropLinkOuter`, `armEnd`,
  `armRoot`, an optional `bearing` and a `mount` (`rocker`, `upperArm`,
  `lowerArm`, `upright`). The older keys `rocker`, `armOuter` and `armPivot`
  still read, and are written back the new way. A bearing makes the bar's axis
  that side's own (root to bearing) and `setAntiRollAxis()` leaves it alone;
  without one the axle sets the root-to-root axis. Either way each side's axis
  is turned by `barAxisPointingLeft()` so the right side's is the *reversed*
  mirror image of the left's -- the plain mirror image turns the rotation round
  and a pure bump reads as twist.
- `mechanism.upright.wheelAxis` is a second point on the **wheel's own axis of
  rotation** (`{corner}_WheelAxis`), rigid with the upright. It is what says
  which way the wheel points -- static toe, which no other hardpoint in a table
  can state, and static camber with it -- and it is what the wheel *model* is
  turned by. With it named, `mechanism.upright.contactPatch` is optional: the
  patch is **computed**, a tyre radius from the wheel centre straight down the
  wheel's own plane (`contactPatchFor()`), and it is recomputed at every pose
  rather than carried rigidly, because a tyre stays on the road while the wheel
  leans. What a named patch supplies is the **height of the ground**, for a
  workbook measured from a chassis datum; without one the ground is `z = 0`.
  With no axis point named, the old rule stands -- the axis is inferred from the
  patch under the wheel centre, zero toe assumed -- and the computed patch comes
  out exactly where the workbook put it, so nothing about an older project moves.
  Static angles the project states outrank both; see "Static camber and toe".
- **Which axle has a steering rack is the corner's business, not a point's.**
  A `corners` entry may name `"steering"`: the hardpoint that axle's rack drives
  (the inboard tie rod end, with `{corner}` still in it). An axle that names none
  is not steered -- rack travel leaves its toe link alone and the analysis dock
  does not offer it a steer sweep. The compatibility rule is the whole of it:
  **a template that says nothing anywhere leaves every axle steered**
  (`LinkageTemplate::steeringDeclared()`), which is what every project written
  before the role existed relies on; one that says something is taken literally.
  `CornerSpec::steeringStated` is why "no axle on this car steers" survives a
  reload instead of reading as a template that was never asked.
  This is not a `PointType`: both ends of a toe link are bolted to something on
  either axle, and what tells a rack from a bracket is the car, not the joint.
  `AxleSolver::build()` puts the corner's answer into `MechanismTemplate::
  steeringRack` before instantiating, so it goes through the same `{corner}`
  substitution and the same mirror rule as every other role.
- **Linkage > Steering Rack...** edits it, and the template is *patched* rather
  than rewritten (`setTemplateSteering()`) for the same reason
  `writeHardpointsXlsx()` splices a workbook: the file is the user's, and notes,
  parts and keys a later release adds have to come out the other side. A project
  whose template predates the role and is recognisably the built-in one gets the
  answer written in on open (`LinkageDocument::adoptTemplateSteering()`); one
  that is somebody's own is left alone and said so about in the status line.
  The dialog asks it the way the car is described -- where is the rack attached
  -- not in terms of what the solver does with the answer.
- **A project file that is about to be replaced is read through
  `Project::readFile()`**, which has closed it again by the time it returns.
  `writeFile()` replaces a file by renaming a temporary over it, and Windows
  refuses to replace a file any handle has open, this process's own included. A
  `QFile` still open in the scope of the write is what made the steering fail
  there with "Access is denied" while Linux let it through.
- **A segment between two chassis-fixed points is not drawn.** `groundedPoints()`
  (in `HardpointConfig.*`, a flag per row because the viewport holds its parts as
  indices and has no names to look a configuration up by) flags every point whose
  `PointType` is `ToBody`, and `ViewportWidget::rebuildLinkageVertices()` drops a
  segment with both ends in it: the edge that closes a wishbone's A runs pivot to
  pivot, where there is no member. The chain stays `closed` -- that is the
  topology, and both the solver and `inferHardpointConfig()` read it -- so this
  is the renderer's alone, and `setHardpoints()` drops the flags with the parts
  for the same reason. A rocker's axis chain is two chassis points too, and goes
  the same way on purpose. `MainWindow::syncGroundedPoints()` follows the
  *configuration* rather than the linkage, because a point's type is edited in
  the table long after the parts were resolved.
- A template with **no `mechanism` block** -- one written before the solver
  existed, which is what older projects still hold -- is read with the built-in
  mechanism assumed and `LinkageTemplate::mechanismAssumed` set. Without it the
  parts draw while nothing else works: no corner solves, and every row of the
  hardpoint table reads "unassigned". The fallback lives in the *reader* so that
  every consumer sees the same roles; `builtinLinkageTemplate()` is read with it
  disabled, so it can never be asked to fall back to itself.

## Wheels

**Geometry > Add Wheels** puts a copy of one tyre model and one rim model at
each wheel centre -- a wheel being the two together. The placement is pure and
testable: `src/model/Wheels.*`.

- The dialog asks for **one centre per axle**, from the points the table lists;
  the far wheel goes on that point's mirror image (`mirrorImageName()`: its
  ghost, or a point of the workbook's own at the reflection), and each of the
  two lands in the corner its y says. `WheelSpec` still names all four corners,
  so the far one names a ghost and follows it through renames.

- The `WheelSpec` the project stores names *hardpoints*, not coordinates, so a
  wheel centre that gets edited in the table takes its wheel with it
  (`ProjectSession::placeWheels()` ends every pose, and the coordinate-edit path
  poses the car again, for that reason).
- **A wheel is bolted to its upright, so it turns with it.** `WheelPlacement`
  carries a rotation as well as a centre: `SimulationPose::wheelRotations()`
  reads `CornerPose::uprightMotion` out of the current poses, keyed by
  `CornerPose::wheelCenterName`, and `orientWheels()` puts it on the placements.
  Without this the models slide about the car on steering lock without ever
  pointing anywhere -- which is what they used to do.
- **Under that turn is the static camber and toe.** A wheel model is assumed to
  be drawn upright and square to the car, its axis along Y, with no camber of
  its own. `Simulation::designWheelAttitudes()` turns that axis onto each
  corner's design spin axis -- stated angles, the wheel axis point or the patch,
  whichever the solver bound -- and `WheelsDocument::place()` applies it first,
  whether or not anything is being simulated, so the models lean the way the
  measures say they do. `orientWheels()` composes onto what a placement already
  has, which is what lets the two go on one after the other.
- The mirror comes *before* the rotation in `wheelTransform()`. The rotation is
  a real one, measured on that corner of the car; mirroring it would steer the
  far wheel the wrong way.
- **In a roll the body rolls, and takes the wheels with it.** A roll sweep is
  solved in the car's own coordinates with the road tilted under it, which is
  where its numbers belong, and they stay there. The viewport draws the other
  picture: a level road, and the monocoque turned about the roll axis through
  the axles' design roll centres (`rollAxisThrough()`, `bodyRollMotion()`),
  because turning about the roll centres is what leaves the contact patches
  where they were. `SimulationPose::bodyMotion` moves every point in
  `SimulationPose::layOver()`, the geometry through
  `ViewportWidget::setMeshTransform()`, and each wheel after its upright's own
  turn. Only when every axle is posed: a body
  cannot roll with one left behind, so with "Move all axles" off the chassis
  stays put.
- **The corner decides which side a copy is on, not the sign of y.** The user
  says which point is the front left one. `WheelModelSide` says which side the
  models were drawn for, and the copies on the other side are mirrored in Y --
  a rim is dished, so one model cannot simply be dropped onto all four centres.
- The anchor that lands on the hardpoint is the centre of the model's *own*
  bounding box, computed per body, because the wheel and the rim are two
  different boxes. `alignToCenter = false` places by the model's own origin
  instead, for a model already positioned in vehicle coordinates.
- Both models are copied into `wheels/` under fixed names (`tyre.<ext>`,
  `rim.<ext>`) through `Project::importAssetAs`, because two files that happen
  to be called the same thing would otherwise be one file. `WheelsRef::tyre` is
  written under `"tyre"`; a manifest from before that has it under `"wheel"`,
  pointing at `wheel.<ext>`, and still reads. Nothing on disk is renamed.
- The viewport keeps the models and the placements apart: `setWheelModels()`
  re-uploads meshes, `setWheelPlacements()` is a handful of matrices. One mesh
  is uploaded once and drawn per corner with its own model matrix, so four
  wheels cost four draw calls rather than four buffers.

## The analysis plots

`src/app/PlotWidget.*` draws one measure of one or more axles' sweeps, overlaid;
`AnalysisPanel` holds exactly one of it. There used to be a plot per ticked
curve in a scrolling grid; that was a misreading of what Lotus does, which is one
graph and *visibility* toggles for what is in it (issue 8).

- **Colours come from the palette**, mixed from `Base` and `Text`, the same rule
  as the hardpoint table. The hover readout is `Window` and `WindowText`: a fixed
  white box written in the palette's text colour was white on white on a dark
  desktop.
- **A curve is never stretched past `sweepMeasureResolution()`** -- a tenth of a
  millimetre, a hundredth of a degree. Less movement than that over the whole
  sweep is drawn flat in a band that wide. Without it a roll centre sitting on
  the centreline through a bump filled the plot with the solver's rounding,
  under an axis that read "0.000" at every tick. Readouts go through
  `sweepValueText()`, which never prints "-0.000".
- Which curve is plotted is `SimulationState::measure`, by key. `"measures"` is
  still written beside it as a list of one, so the builds with a plot per curve
  open on the same one; a manifest of theirs reads back its first.
- **Which axles are drawn is `SimulationState::plotAxles`**, by corner token,
  one Show checkbox each, a colour each (`PlotWidget::axleColor()`, by the axle's
  place among *all* axles, so the front keeps its colour with the rear hidden).
  A manifest without the key shows the one axle it was sweeping, `axle`; the key
  is always written, so an empty list is not mistaken for that. Empty means
  every axle. The window sweeps `AnalysisPanel::sweptAxles()` -- the ones shown,
  less any without a rack in a steer sweep, whose checkbox is greyed out.
- `axle` is no longer what is plotted: it is what the position drives, the one
  the viewport moves when "Move all axles" is off, and what the readout shows.
- Which wheels are drawn is `SimulationState::sides` (`SweepSides`: both, left,
  right), the Left and Right checkboxes: solid for the left, dashed for the
  right. It reaches the plot (`setSides()`) and the readout, which hides the
  other column and writes the axle-wide rows into the one left showing.
  Axle-wide measures are one curve per axle whatever it says. Neither the last
  axle nor the last wheel can be unticked: an empty plot reads as a fault.
- Export CSV writes what is shown, through `sweepsToCsv()`: the axles side by
  side, prefixed with their labels, and only the wheels ticked. One axle with
  both wheels is exactly `sweepToCsv()`, which a test holds it to.
- **Camber** is to the body; **Camber to ground** (`CornerPose::camberToGround`)
  is to the road. They are one number except in a roll sweep, where the road is
  tilted under the car (`z = -y tan(roll)`) and they part by the whole roll
  angle. `measure()` sets it equal to camber; `poseFor()` overwrites it in roll,
  from the tilted road's normal -- the corner does not know the roll angle.
- **The installation ratio is compression per bump**, positive for a damper
  bump compresses, the way a motion ratio is quoted. Until 2026-09-12 it was the
  length change, so the user's car read -1.04; the tests used to check only its
  magnitude, which is how that went unnoticed. They check the sign now.

- **The side-view instant centre** (`CornerPose::sideViewCenter`) is the
  front-view one's construction pierced by the longitudinal plane through the
  wheel centre; with side-view arms parallel it is invalid and
  `CornerPose::instantAxis` says which way it lies. **The pitch centre** is the
  car's, per side: the front and rear lines from contact patch through that
  centre, crossed (`pitchCentreOf()`). It needs two axles at one instant, so it
  is filled in afterwards by `assignPitchCentres()` -- over the sweeps in
  `SimulationRunner::sweepsFor()`, over the pose in `Simulation::poseAt()` with
  all axles moving -- and every axle carries the same pair, which is why the
  plot draws a car-wide measure (`sweepMeasureIsCarWide()`) once. Not in steer.
- The plot's readout gives each curve's **slope** at the marker (or under the
  pointer), `sweepMeasureSlope()`: a central difference over the neighbouring
  samples, one-sided at an end or beside a gap.

## Static camber and toe

**Linkage > Static Camber and Toe** is Lotus's Set Static Angles: per axle, two
numbers (`StaticAlignment`, degrees, signed like the measures), stored in the
manifest under `alignment`, keyed by corner token. Not the template, which says
what the car is made of, and not the workbook, which holds points.

- **Precedence in `CornerSolver::bind()`**: stated angles, else the table's
  `{corner}_WheelAxis` point, else the contact patch under the wheel centre
  (camber only, zero toe), else an upright wheel. `CornerSolver::wheelAttitude()`
  says which; the dialog shows it, so an unticked axle tells the user where its
  numbers came from. An axle not in `alignment` behaves exactly as before.
- `spinAxisFor()` builds the axis so the measures read the angles straight back
  -- camber is the axis's inclination, toe its plan angle -- and the far side
  gets the same pair through `AxleSolver::build()`, which is its mirror image.
- With angles stated, the contact patch is computed (as it already was with a
  wheel axis point) and a patch *point* supplies only the ground height; a wheel
  axis point is re-placed on the stated axis at its own distance from the
  centre, so the posed marker is the axis actually used.
- The dialog builds each axle once **without** the project's angles to find
  what the hardpoints say; a newly ticked axle starts from there, not from zero.
  OK replaces the angles of every axle it showed and keeps those of an axle that
  does not solve today.
- The static camber the team's workbook carries is easy to miss: a patch 0.8 mm
  outboard of a wheel centre 228.6 mm up is -0.2°. That, not the solver, is what
  made the camber curves disagree with Lotus.

## Springs, bar and tyres

**Linkage > Springs and Tyres** states `AxleRates` per axle -- spring N/mm, bar
Nm/deg at the bar, tyre N/mm -- stored in the manifest under `rates`, keyed by
corner token, beside `alignment` and for the same reason. They are **not** in
`EditState`: they move no point, so the dialog records no step.

- `src/model/Compliance.*` is the whole of the physics, pure and in the core.
  The force at a contact patch is the springs' stored energy differentiated
  against that patch's own rise (`axleSpringing()`), so a motion ratio that
  changes through the travel and the bar's coupling of the two sides are in it
  without being named. The spring is taken to sit on the damper; an axle whose
  mechanism has no damper cannot be sprung (`AxleSolver::canDeflectTyres()`).
- **Everything is a change from the design position**, which is the car at its
  static ride height. That is why no preload and no corner weight is asked for.
- With rates an axle's bump and roll samples carry `AxleSample::loads` whether
  or not the tyres give way; `SweepResult::hasLoads` is what adds the CSV
  columns, so a sheet of an axle without rates is byte for byte what it was.
- **`SweepSpec::tyreCompliance` never changes what the input means.** A bump is
  the *wheels'* travel, tyres or none: `squashTyresUnder()` leaves the wheels where
  they are and puts the tyre's deflection on top, so the sweep parameters' travel
  and the motion ratio over it are the same with the box ticked. Until 2026-12-26 a
  bump was then the body against the road, and 33 mm asked for moved the wheel 23.
  Do not bring that back. A roll is an angle of the body to the *road* either way:
  `solveCompliantAxle()` shares the road's rise out between suspension and tyre
  until each patch carries what its tyre's deflection makes, and wheel travel is a
  result. Off, or on an axle without rates, the old path runs untouched -- the
  compliant one is a separate walk (`walkCompliant()`), because the bar makes it
  solve both sides of a sample together where the rigid one solves each side on
  its own.
- The returned pose is the suspension's, with its contact patch moved up by the
  deflection onto the road (`settleOnRoad()`), so the roll centre is measured
  from where the tyre actually stands. Camber, toe, scrub and the rest are the
  suspension's own.
- A roll is a pure roll at fixed ride height, as it always was: the axle's two
  load changes need not sum to zero.
- The switch is `SimulationState::tyreCompliance`, the "Include tyre stiffness"
  box in the sweep parameters window, and it reaches the viewport's pose through
  `Simulation::poseAt()` as well as the sweep.

## Collision check

**Analysis > Collision Check** (`src/app/CollisionDialog.*`,
`features/CollisionFeature.cpp`) gives the least distance between two things
picked from two dropdowns -- any part or **one tube of it**, the rim or tyre at
a corner, or the chassis -- three ways: **at ride height with the rack
anywhere** (the static clearance a car is signed off on at any steering
position), **anywhere** (rack anywhere, wheels anywhere from full rebound to
full bump), and straight ahead at ride height. Each with where in the travel
and on which tube. Below zero the headline says "Collision at" that position.
It recomputes on every change of the choice or the settings.
`src/model/Collision.*` (core, `test_collision`) does it on tables, so it needs
no window.

- **The travel is the sweep parameters' ranges, not the current sweep**:
  `steerTravel`, `bumpTravel`, `reboundTravel` (`CollisionTravel`), whichever
  kind the panel shows. A closest approach at full lock *and* part bump is the
  normal case, and one sweep variable cannot find it.
- **It searches, it does not walk.** `minimumDistance()` asks a
  `CollisionFrameSource` for the car at whatever (rack, wheel travel) it wants:
  a 2 mm grid, then ever finer steps round its closest point down to 0.1 mm --
  a few hundred positions where a fine grid would be tens of thousands. The
  feature answers through `Simulation::poseAtWheelTravel()`, which solves the
  corners and nothing else, and caches each position for as long as the dialog
  is open. Do not go back to `poseAt()` there: through `sampleAxleAt()` it
  solves every corner three times for the installation ratio and was most of
  what made the first version take seconds.
- **A mesh is not asked where it cannot matter.** The distance to a surface
  changes no faster than the point moves, so `SkippingWalk` skips every sample
  the last measured one proves cannot come under the record (or the ceiling the
  search hands in). That is what lets a tube be sampled every millimetre.
- A `CollisionTarget` is written as a key (`collisionTargetKey()`): the part's
  `LinkagePart::id`, `#member:<part id>|<from>|<to>`, `#rim:frontLeft`,
  `#tyre:rearRight` or `#chassis`. The hash keeps a wheel apart from a part a
  template happens to call "rim". `collisionTargets()` is what the dropdowns
  offer: parts with a member, each followed by its tubes when it has more than
  one, a rim and a tyre per corner the wheel spec names when that model is
  loaded, the chassis when there is one.
- Every member is a capsule round the line drawn for it, of
  `CollisionSettings::radiusOf()`: its own radius from `memberRadii` -- keyed
  by its two ends' names in alphabetical order (`collisionMemberKey()`) --
  else `memberRadius`. A wishbone's two legs are rarely one tube. A line
  between two chassis points and a wheel's construction lines are not members.
- **Two parts are not compared within `jointClearance` of where they meet**
  -- including through two rows that are one place at design, a strut's
  pushrod end and damper eye -- **nor of a third part they both meet**: that is
  how a tie rod is still checked against the lower wishbone (both on the
  upright) while a pushrod picking up beside a ball joint does not read as
  touching its wishbone.
- Against a mesh a member is sampled along its length. Against the chassis it
  is kept the joint clearance away from its own chassis mounts; a wheel is
  nothing's mount. The distance is unsigned, so a member inside the tub reads
  as close; "straight ahead at ride height" is what tells a static closeness
  from one the travel causes.
- **A rim or tyre is measured in its model's own frame.** Each frame carries
  the wheel placements (`placeWheels()` in `Simulation.*`, which
  `WheelsDocument::place()` is now a call of), and a sample is mapped by the
  inverse of `wheelTransform()` before the model's `MeshQuery` is asked. The
  transform is rigid with a +-1 mirror, so the distance survives it.
- Between two meshes the distance is from the vertices of the one with fewer
  (strided to 20000) to the other's surface: as fine as that tessellation, and
  the dialog says so. A tyre against its own rim is refused -- they always
  touch -- and so is a part against itself or one of its own tubes.
- The meshes stay the viewport's (`rimMesh()`, `tyreMesh()` beside `mesh()`);
  `WheelsDocument::rimQuery()`/`tyreQuery()` cache their queries the way
  `ChassisDocument::query()` does, dropped whenever the models are read again.
- The settings, the per-tube radii and the two keys are in the manifest under
  `collision`.

## Exporting the car posed

**Hardpoints > Export Posed Workbooks** (`features/PoseExportFeature.cpp`,
`src/app/PoseExportDialog.*`) writes one workbook per pose ticked in a 3x3 grid:
the rack at either end of its travel or centred, against every wheel at full
bump, ride height or full rebound -- what the team checks the CAD against.
`src/model/PoseExport.*` (core, `test_pose_export`) is which poses there are,
their manifest keys (`"+-"`: full left lock, full rebound), what each is worth
in millimetres and what its file is called.

- The travel is `sweepTravel()` (`SharedCommands.h`, defined in
  `CollisionFeature.cpp`): the sweep parameters' ranges, the same ends the
  collision check searches.
- A pose is `Simulation::poseAtWheelTravel()` laid over the table, written
  through `HardpointDocument::writeTableTo()` -- the project's own workbook as
  the template, so the files read like it.
- **The ghosts are written**, unlike every other workbook write: a steered car
  is not its own mirror image, and the far side is half of what is being
  checked. They go down the append path like any point the workbook lacks.
- At ride height a computed contact patch (stated angles, or a wheel axis
  point) is where the solver puts it, which need not be the workbook's.
- What was ticked, the folder and the name are in the manifest under
  `poseExport`, saved when the user says Export.

## Comparing with Lotus

Every measure was checked on 2026-09-12 against an independent solve of the
26_DY car (Newton on the upright as a free rigid body, no shared code): 146 CSV
columns, bump, roll and steer, both axles, with and without stated angles, all
within the CSV's 5e-5 rounding. A disagreement with Lotus is a convention, not
arithmetic: Lotus's frame is X rearward and **Y right**, its positive roll leans
the body **left** (ours, right-handed about +X forward, lifts the left side), its
rack travel is likely signed the other way, its static angles come from Set
Static Angles, and in roll it may be plotting camber to the ground. Camber, toe,
caster and kingpin are signed the same in both. README's Analysis section has
the table.

## Updating itself

An installed copy checks GitHub on startup and offers to replace itself. Three
pieces have to agree, and they are in three different files:

- The exe carries `SUSPKIN_BUILD`, the release workflow's run number, passed in
  as `-DSUSPKIN_BUILD_NUMBER=`. It is **0** for a local build, and build 0 is
  never out of date — otherwise a developer's own build would offer to overwrite
  itself with a release one.
- The release publishes `version.json` beside the binaries, written by the
  workflow's "Write the update manifest" step. It is fetched from
  `releases/latest/download/version.json`, which is a fixed URL because the tag
  is rolling. No API call, so no token and no rate limit.
- `packaging/windows/suspkin.iss` has a `[Run]` entry gated on `/RELAUNCH=1`.
  The updater runs the installer with `/SILENT`, which makes Inno skip the
  ordinary post-install launch, and a silent update that never came back would
  look like a crash. Nothing else passes that switch, so an unattended install
  still starts nothing.

The build number is what is compared, not the version: the tag is always
`latest` and `VERSION` in CMakeLists barely moves, so neither can answer "is
this newer than what I am".

**The installer is downloaded and executed, so it is verified first.** The
manifest carries a SHA-256 and a size; `UpdateChecker` refuses anything that
does not match, and `parseUpdateManifest()` refuses a manifest whose URL is not
HTTPS on a GitHub host. Do not relax either — they are the whole reason this is
an updater rather than a way to run what the network hands over.

Only `InstallKind::Installed` ever updates, detected by the `unins*.exe` the
installer leaves beside the exe. A portable unzip never even asks the network:
Windows holds its own files open, so nothing can overwrite them from inside, and
there is no uninstaller to repair a half-finished swap. Linux is packaged by
pacman, which owns those files.

## Commands, the ribbon and icons

Every command is **one `QAction`**, and every place it appears is a view of that
one object: a ribbon button (`setDefaultAction()`), a menu entry, a shortcut.
Enabled state, checked state and tooltip therefore cannot disagree between them.
No ribbon button has a slot of its own.

**The window does not know what the commands are.** `src/app/framework/` is the
layer they register into and `src/app/features/` is where they come from:

- A **feature** (`Feature`) is one area of the application. It is handed an
  `AppContext` and registers its commands; `FeatureRegistry` collects them
  through the `SUSPKIN_FEATURE(Type)` macro at the bottom of each feature's
  `.cpp`, so **adding a feature touches no file that already exists**. That
  works because features are compiled into the executable -- a static
  initialiser in an archive member nothing refers to is dropped by the linker,
  so they must never move into `suspkin_core` without `--whole-archive`.
- A `CommandSpec` carries what a command says, **where it appears** and **when
  it can be used**, all four in one place. `enabledWhen` is a predicate beside
  the command it governs, which is what replaced one function that had to know
  every command there was. `ribbon` is a *list* of slots: Show Parts is on the
  Linkage tab and the View tab, one command in two views.
- `buildRibbonFrom()` builds the tabs out of what the commands asked for.
  Groups appear in the order of their earliest command, so `RibbonSlot::order`
  (spaced in tens) is what places things -- never the order features happened
  to register in, which is link order and unspecified. `ribbonPages()` is the
  one list adding a *tab* touches; adding a *command* touches only its feature.
- `CommandRegistry::all()` is what arms the shortcuts, filled in as commands are
  built. It used to be written out by hand, which is a list that quietly loses a
  command the day somebody adds one and forgets.
- **Every command body is in its feature.** `WindowActions`, the seam the bodies
  waited behind while they moved, is gone; a new command's body goes in the
  feature that registers it, and the window does not get a method for it. What
  one feature needs from another -- importing a chassis or a workbook, making a
  workbook for points that have none -- is declared in
  `features/SharedCommands.h` and defined in the feature that owns it.
- **A feature file stays under about 400 lines.** One that would grow past it is
  split into two features in two files, as the workbook, generate and mechanism
  features were split off: a feature registers itself and `RibbonSlot::order`
  places its buttons, so splitting a file moves nothing on screen.

- **There is no menu bar.** `setMenuWidget(m_ribbon)` makes the ribbon the whole
  of the window's chrome; the tabs say what the menus said, Help among them.
  **File is the only `QMenu` left** (beside the Views split menu), opened by the
  ribbon's accent button, because what is in it -- the project itself, and the
  way out -- is not a tab's worth of commands. **Never call
  `QMainWindow::menuBar()`**: on a
  window whose menu widget is not a `QMenuBar` it makes one and installs it
  through `setMenuWidget()`, which `deleteLater()`s the ribbon.
- **Every command action is added to the window** (`finishCommands()`, in
  `framework/WindowChrome.*` with the File menu and the ribbon, ends in
  `addActions()`). A shortcut is live only while a widget the action is on is
  visible, and a button on a tab that is not showing is not visible -- without
  this, `Ctrl+I` would die whenever another tab was selected.
- `setIconText()` is the ribbon's shorter label, which the menus never see; a
  `\n` in it is where a large button's label breaks. `commandToolTip()` builds
  "*Label* (*shortcut*)" plus the status tip, because a tool button shows the
  tooltip and Qt adds neither by itself.
- **Icons only through `Icons::get(Icon::...)`** -- an enum, so a typo is a
  compile error rather than a blank button. They are Tabler SVGs committed under
  `resources/icons/` (the Arch build has no network), fetched by
  `tools/fetch_icons.py` at the pinned tag. A new one needs the file, a name in
  `SUSPKIN_ICONS` in CMakeLists.txt and a line in the table in `Icons.cpp`;
  `test_icons` fails until the three agree. `ThemedIconEngine` writes the
  palette's colour into the SVG before rendering, per mode, and caches by
  `QPalette::cacheKey()`, so light and dark need nothing from the caller. Qt6::Svg
  is linked by the **application only**; `suspkin_core` stays Core + Gui.
- **A dock's float and close buttons are ours too** (`themeDockTitleButtons()`,
  `src/app/DockTitleButtons.*`): the platform's are grey on grey on a dark
  Windows 11. A proxy style is set on the two buttons alone -- never on the dock
  and never a `setTitleBarWidget()` -- so the title bar, dragging, re-docking and
  double-clicking stay Qt's own. It picks the icon by the button's Qt object
  name, because QDockWidget puts the style's standard icon back on every float.
- A checkable action sets `setIconVisibleInMenu(false)`: a menu marks it with its
  tick, and the icon is for the ribbon. A checked button that is disabled draws
  its highlight at half strength -- still saying the setting is on, without
  reading as something that can be pressed.
- **Panel toggles are not `toggleViewAction()`.** `PanelAction` opens a panel,
  raises it when it is tabbed behind another -- where `toggleViewAction()` would
  *close* the panel the user was reaching for -- and closes it only when it is
  already in front. A dock tabbed behind another is not hidden but moved out of
  the window, so what answers "is it in front" is `visibleRegion()`, not
  `isVisible()`. `Ctrl+H` and `Ctrl+K` live on these actions alone: two actions
  sharing a shortcut fire neither.
- **Letting go of a floating panel is what docks it.** On Windows a floating
  dock has a native frame, and QDockWidget ends a drag on it only at the next
  non-client move that reaches the dock -- the move loop swallows the button-up,
  and the release Qt synthesises after it is ignored everywhere but macOS. If
  the pointer leaves the title bar first, or the window is moved before, the
  panel never docks. `endNativeDockDragOnRelease()` (`src/app/DockDragEnd.*`)
  ends it on that release. `QT_QPA_PLATFORM=offscreen` frames floating docks
  natively too, which is how `test_dock_redock` takes the Windows path on Linux;
  X11 and Wayland never do, which is why this never showed there.
- **The ribbon's own state is project state**, in `WindowState`: which tab (by
  **key**, not index, so a tab added later cannot move an older project) and
  whether it is collapsed. Restored under `loading()`, every change ends in
  `markDirty()`.
- `Ribbon`, `RibbonPage` and `RibbonGroup` are a few hundred lines rather than a
  library: `QTabBar`, `QStackedWidget` and buttons that paint themselves from the
  palette, the same rule as the hardpoint table. Nothing in it holds a colour of
  its own.
- **The application icon** is committed as PNGs in `resources/appicon/`:
  `suspkin.png` is embedded as `:/appicon/suspkin.png` and set as every
  window's icon in `main()`, and the sized ones are installed into the Linux
  icon theme under the name `suspkin.desktop` asks for. The exe's icon is
  `packaging/windows/suspkin.ico`, through `suspkin.rc` and the installer's
  `SetupIconFile`; a new icon has to be put into both.
- `--screenshot-window <png>` grabs the whole window, so the ribbon is checked
  headlessly the same way the renderer is.

## Layout and layering

```
src/geom/     Aabb, TriMesh, vertex welding and edge extraction, and MeshQuery:
              rays and distances against an imported mesh
src/model/    Hardpoint, HardpointTable, hardpoint mirroring, what each point
              is for and the rules that check it, the linkage a template
              resolves to, where the wheel models are placed, the solver and
              its sweeps, the graph of bodies and joints a corner is solved
              as and the solver of it, the Simulation that binds every axle and poses the
              car, the generator that runs it the other way -- design
              targets to hardpoints -- the rocker designed as a part, putting
              a point a distance off the chassis, and the undo history of the
              points
src/io/       STL and STEP readers behind importMeshFile(), a minimal ZIP
              reader/rewriter, the hardpoint workbook reader/writer, and the
              linkage template reader/writer
src/project/  the project format: manifest, assets, view state, hardpoint edits
src/update/   what a release says about itself: parsing and comparing the
              version.json a release publishes. Pure, so it is tested without
              the network
src/render/   Camera, the move gizmo's geometry, GPU buffers, the OpenGL
              viewport, navigation gizmo, mode selector
src/app/      MainWindow, AppController, the project launcher, the mirror dialog,
              the hardpoint configuration table -- its model, its delegates and
              its dock -- the arrows and the X/Y/Z field that move a point in
              the viewport, and the dialogs for a new point, a generated corner
              and the template's parts
src/app/session/    the live state an open project is unfolded into, with no
              widget in it: ProjectSession and its five documents -- chassis,
              hardpoints, linkage, simulation, wheels
src/app/framework/  what a feature registers into: the command registry, the
              ribbon's tabs, the window's chrome, and the context a feature is
              given
src/app/features/   one file per area of the application -- the project,
              geometry, wheels, the workbook, the points, generating them, the
              linkage, the mechanism, analysis, editing, the view, the panels,
              help. Each registers its own commands and nothing else names it
```

`suspkin_core` is a static library with **no OpenGL and no widgets** — geometry,
IO, the project format and the camera all live there so they can be tested
headlessly. `Camera` and `DisplayMode` are in `src/render/` but belong to the core
library for exactly that reason. Keep it that way: if something new is testable
without a graphics context, it goes in the core.

## The session layer

`MainWindow` is the window: the viewport, the two docks, the ribbon, the status
line, and `AppContext`. What the project is unfolded into -- everything a
command reads or changes -- is `src/app/session/`, and holds no widget:

- `ProjectSession` owns the `Project`, the debounced save, the loading flag and
  the undo history, and runs **the cascade**: `resolveFromTable()` resolves the
  parts, fills in the configuration, binds the axles, runs the sweep, poses the
  car and places the wheels, in that order. `resolveMechanism()`,
  `resolveSimulation()`, `resolvePose()`, `runSweep()` and `placeWheels()` are
  the tails of it that something smaller needs.
- It announces each step as it goes -- `partsResolved`, `axlesBound`,
  `sweepRun`, `posed`, `wheelsPlaced`, `resolved` -- and the window draws each
  one as it arrives (`MainWindow::connectSession()`). **The axles are announced
  before the sweep runs**, because the panel's axle box has to follow them before
  anything asks it which axle is chosen; `test_session` checks the order.
- What the solve is asked for is a `SimulationRequest`, plain data the window
  reads off the analysis panel. It is read afresh at every step through
  `setRequestSource()`, for the same reason.
- `HardpointDocument` is the baseline, the workbook and the model;
  `LinkageDocument` the template, the steering note and the parts; `SimulationRunner` the bound
  axles, the sweep and the pose; `WheelsDocument` the placements; and
  `ChassisDocument` what the status line says about the chassis and the
  `MeshQuery` the generator casts rays at. The mesh itself is the viewport's: a
  million triangles are not worth holding twice.
- **A document never shows anything.** What it has to tell the user comes back
  as a `SessionMessage` -- a title and a text, because one call can fail more than
  one way and only the document knows which -- and the caller hands it to
  `AppContext::showProblem()`. That is what lets `test_session` compile the whole
  layer into a test binary with no window.
- A feature reaches all of it through `AppContext::session()`. `project()`,
  `markDirty()` and `saveProject()` are kept beside it because they are how a
  feature says "this is the project's".

`AppController` owns the single `MainWindow` and swaps it out wholesale when the
user changes project, so nothing survives from one project into the next. Its
signals from `MainWindow` are queued, because a window cannot be destroyed from
inside its own menu handler. `QApplication::setQuitOnLastWindowClosed(false)` is
set in `main()` because there is a moment between two projects with no window.

## Conventions worth knowing

- Coordinate frame is **ISO 8855 / DIN 70000**: X forward, Y left, Z up,
  right-handed. Mirroring "to the other side" therefore negates **Y**.
- Hardpoint coordinates are `double` end to end; only the renderer sees `float`.
  Rounding a value the user never touched would show up in their file as a change
  they did not make.
- Failures come back as messages (`MeshLoadResult::error`, `HardpointLoadResult`,
  a returned `QString`), never as exceptions, so the caller can put the text
  straight in front of the user.
- The camera is a turntable with a fixed world up, not an arcball — "up" is what
  camber and caster are read against.
- **A path handed to Open CASCADE is UTF-8**, not the local 8-bit encoding:
  `path.toUtf8()`, never `QFile::encodeName()`, whose Windows encoding is still
  the ANSI codepage. One umlaut in the user's own home directory was enough to
  make every STEP import there report an unreadable header.
- Warnings are on but `-Werror` is not, on purpose.
- `CMakeLists.txt` uses the range form `3.24...3.28`: this machine has both CMake
  3.28.1 (from STM32CubeCLT, first on `PATH`) and 4.4.1.
