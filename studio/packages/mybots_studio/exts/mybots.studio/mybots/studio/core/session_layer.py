"""Everything the app authors on the open campus stage stays in the stage's session layer, which is never saved (Q14,
writer E 2026-12-27).

Writes into the stage's current edit target reached the campus file's root layer, because USD makes the root layer
the edit target when a stage opens: the render products of the RTX output and live view sensors (Kit's hydra textures
author them), and what physics writes while the timeline plays (PhysX writes into the edit target it finds when a
simulation starts: the calibration turntable, the car). keep_in_session_layer() makes the session
layer the edit target as soon as the campus is open (scene_setup.open_garage) and again before the timeline plays
(rtx_output.timeline_playing).

Replicator puts render variables in the ROOT layer on purpose when write_to_session_layer is True, its default
(omni.replicator.core scripts/create.py render_product: ``ctx = Usd.EditContext(stage, stage.GetRootLayer()) if
write_to_session_layer else nullcontext()``), and NVIDIA's RTX lidar sensor calls it without that argument
(isaacsim.sensors.experimental.rtx impl/_sensor_base.py, _create_render_product_and_attach): the lidar's
GenericModelOutput render variable, /Render/Vars and its render product's orderedVars. replicator_into_edit_target()
passes write_to_session_layer=False while it is open, so these follow the edit target (SessionEdit around it).

File > Save (Developer mode) makes Kit copy the viewport camera's values into the root layer, among them the app's
framing and see-through cut, which are session-layer values (omni.kit.widget.viewport widget.py on_usd_settings_saving
and impl/utility.py save_implicit_cameras: customLayerData cameraSettings and every authored attribute of the implicit
cameras, inside ``Usd.EditContext(stage, root_layer)``), when /app/omni.usd/storeCameraSettingsToUsdStage is on;
omni.usd writes the render settings there when /app/omni.usd/storeRenderSettingsToUsdStage is on.
keep_in_session_layer() turns both off for the running app (never saved: not /persistent); the app frames the view
itself when it opens the campus.

Kit lists every render product in the products of its global render settings, /Render/OmniverseGlobalRenderSettings,
and Kit's viewport defines that prim in the ROOT layer when the campus opens (NC76). Kit adds the app's render
products to that list there, although the products themselves are in the session layer (the lead's Kit check,
2026-12-27: File > Save wrote "Replicator" and two "rtx_sensor_" targets into the campus file).
move_session_render_products() moves such targets to the session layer right before Kit saves (watch_saves).

Nothing composes differently: the same opinions, held by the strongest layer instead of the root layer.
"""
from __future__ import annotations

import contextlib

SAVE_COPY_SETTINGS = ("/app/omni.usd/storeCameraSettingsToUsdStage", "/app/omni.usd/storeRenderSettingsToUsdStage")
RENDER_SETTINGS = "/Render/OmniverseGlobalRenderSettings"
TARGET_LISTS = ("explicitItems", "prependedItems", "appendedItems", "addedItems")
SAVE_ORDER = 10000           # after Kit's own observers of its save events (lower order values are called earlier)
_save_observers = []         # the app's observers of Kit's save events, registered once (watch_saves)


def keep_in_session_layer(stage) -> bool:
    """Kit's copies into the root layer at save are off, the app's render products are taken out of the root layer
    before each save (watch_saves), and the session layer of `stage` becomes its edit target (left as it is when it
    already is). Returns True when the edit target was changed."""
    import carb.settings
    settings = carb.settings.get_settings()
    for key in SAVE_COPY_SETTINGS:
        if settings.get(key) is not False:
            settings.set_bool(key, False)
    watch_saves()
    if stage is None:
        return False
    session = stage.GetSessionLayer()
    if stage.GetEditTarget().GetLayer() == session:
        return False
    stage.SetEditTarget(stage.GetEditTargetForLocalLayer(session))
    return True


def move_session_render_products(stage) -> list:
    """The targets of the root layer's /Render/OmniverseGlobalRenderSettings.products whose prim the root layer does
    not hold (the app's render products, which are in the session layer, and those it removed again) move to the
    same list in the session layer, appended there in the order the stage had: the composed list stays the same, and
    the root layer keeps only Kit's own (defined in the root layer when the campus opened). Returns the moved paths."""
    if stage is None:
        return []
    from pxr import Sdf
    root, session = stage.GetRootLayer(), stage.GetSessionLayer()
    prop = Sdf.Path(RENDER_SETTINGS).AppendProperty("products")
    spec = root.GetRelationshipAtPath(prop)
    if spec is None:
        return []

    def in_root(path):
        return bool(root.GetPrimAtPath(path if path.IsAbsolutePath() else path.MakeAbsolutePath(prop.GetPrimPath())))

    targets = spec.targetPathList
    if all(in_root(p) for field in TARGET_LISTS for p in getattr(targets, field)):
        return []
    composed = list(stage.GetRelationshipAtPath(prop).GetTargets())      # the order the stage has now
    moved = []
    with Sdf.ChangeBlock():
        for field in TARGET_LISTS:
            items = list(getattr(targets, field))
            if not all(in_root(p) for p in items):
                setattr(targets, field, [p for p in items if in_root(p)])
                moved += [p for p in items if not in_root(p) and p not in moved]
        kept = {p for field in TARGET_LISTS for p in getattr(targets, field)}
        mine = session.GetRelationshipAtPath(prop) or Sdf.RelationshipSpec(
            Sdf.CreatePrimInLayer(session, RENDER_SETTINGS), "products", custom=False)
        if mine.targetPathList.isExplicit:
            have = list(mine.targetPathList.explicitItems)
            mine.targetPathList.explicitItems = have + [p for p in moved if p not in have]
        else:
            mine.targetPathList.appendedItems = ([p for p in composed if p not in kept]
                                                 + [p for p in moved if p not in composed])
    return moved


def watch_saves() -> None:
    """Right before Kit saves the open stage (its SETTINGS_SAVING and SAVING events, sent before the layers are
    written; Kit's viewport writes its camera into the stage on SETTINGS_SAVING the same way), the app's render
    products leave the root layer (move_session_render_products), on a stage whose edit target is its session layer
    (the app's campus: keep_in_session_layer). Registered once; without Kit's events it only logs a warning."""
    if _save_observers:
        return
    import carb
    try:
        import omni.usd
        from carb.eventdispatcher import get_eventdispatcher
        context = omni.usd.get_context()

        def before_save(_event=None):
            try:
                stage = context.get_stage()
                if stage is not None and stage.GetEditTarget().GetLayer() == stage.GetSessionLayer():
                    move_session_render_products(stage)
            except Exception as e:                          # noqa: BLE001  (a save is never stopped here)
                carb.log_warn(f"[mybots.studio] render products not taken out of the campus file before saving: {e}")

        for kind in (omni.usd.StageEventType.SETTINGS_SAVING, omni.usd.StageEventType.SAVING):
            _save_observers.append(get_eventdispatcher().observe_event(
                event_name=context.stage_event_name(kind), on_event=before_save,
                observer_name="mybots.studio session layer", order=SAVE_ORDER))
    except Exception as e:                                  # noqa: BLE001  (logged: Kit without these events)
        _save_observers.clear()
        carb.log_warn(f"[mybots.studio] File > Save may write the app's render products into the campus file: {e}")


@contextlib.contextmanager
def replicator_into_edit_target():
    """While open, Replicator's render_product() gets write_to_session_layer=False, also when NVIDIA's sensor classes
    call it (they look it up as ``rep.create.render_product`` when they call it). Replicator's own code runs unchanged;
    the function is put back afterwards, also after an error."""
    import omni.replicator.core as rep
    create = rep.create
    original = create.render_product

    def render_product(*args, **kwargs):
        if len(args) > 5:                                    # (camera, resolution, force_new, name, render_vars, ...)
            args = args[:5] + (False,) + args[6:]
        else:
            kwargs["write_to_session_layer"] = False
        return original(*args, **kwargs)

    create.render_product = render_product
    try:
        yield
    finally:
        create.render_product = original
