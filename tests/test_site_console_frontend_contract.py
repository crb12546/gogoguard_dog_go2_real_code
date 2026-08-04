import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
FRONTEND = ROOT / "apps" / "go2_site_console" / "frontend" / "src"


class SiteConsoleFrontendContractTest(unittest.TestCase):
    def test_map_canvas_does_not_depend_on_deck_default_cjk_glyph_atlas(self):
        for name in (
            "CaptureMap.tsx",
            "ReviewLocatorMap.tsx",
            "RouteEditorMap.tsx",
            "SiteRuleReviewViewer.tsx",
        ):
            source = (FRONTEND / name).read_text(encoding="utf-8")
            self.assertNotIn(
                "TextLayer",
                source,
                "%s must use shapes plus the HTML legend unless a pinned CJK atlas is supplied"
                % name,
            )

    def test_route_editor_uses_the_mature_editable_layer_modes(self):
        source = (FRONTEND / "RouteEditorMap.tsx").read_text(encoding="utf-8")
        self.assertIn("@deck.gl-community/editable-layers", source)
        self.assertIn("ModifyMode", source)
        self.assertIn("DrawLineStringMode", source)

    def test_forbidden_route_conflicts_are_shown_before_save(self):
        safety = (FRONTEND / "routeSafety.ts").read_text(encoding="utf-8")
        route = (FRONTEND / "RoutePage.tsx").read_text(encoding="utf-8")
        map_source = (FRONTEND / "RouteEditorMap.tsx").read_text(encoding="utf-8")
        self.assertIn("segmentDistance", safety)
        self.assertIn("clearanceM = 0.45", safety)
        self.assertIn("routeConflicts.length === 0", route)
        self.assertIn("先调整红色冲突路段", route)
        self.assertIn("forbidden-route-conflicts", map_source)
        self.assertIn("路线冲突，必须调整", map_source)

    def test_object_review_requires_cross_acquisition_comparison(self):
        comparison = (FRONTEND / "EvidenceComparison.tsx").read_text(encoding="utf-8")
        review = (FRONTEND / "ReviewPage.tsx").read_text(encoding="utf-8")
        visual = (FRONTEND / "PotreeComparisonViewer.tsx").read_text(encoding="utf-8")
        self.assertIn("acquisitionComparison", comparison)
        self.assertIn('row.state === "present"', comparison)
        self.assertIn('row.state === "clear"', comparison)
        self.assertIn('contract.id !== "dufomap"', comparison)
        self.assertIn("DUFOMap 区分动静几何", comparison)
        self.assertIn("hasDecisionEvidence(task)", review)
        self.assertIn("PotreeComparisonViewer", review)
        self.assertIn("same_task_bounds_v1", visual)
        self.assertIn("go2-potree-comparison-select", visual)
        self.assertIn("框内有几何占用", visual)
        self.assertIn("框内可见且为空", visual)
        self.assertFalse((FRONTEND / "PotreeReviewViewer.tsx").exists())
        self.assertFalse(
            (ROOT / "apps" / "go2_site_console" / "frontend" / "public" / "potree-review.html").exists()
        )

    def test_site_access_rules_do_not_require_point_cloud_judgment(self):
        review = (FRONTEND / "ReviewPage.tsx").read_text(encoding="utf-8")
        rules = (FRONTEND / "SiteRuleReviewViewer.tsx").read_text(encoding="utf-8")
        self.assertIn("SiteRuleReviewViewer", review)
        self.assertIn("task.decisionReadiness.ready", review)
        self.assertIn("物业规则或现场人员圈选", rules)

    def test_review_location_is_a_versioned_real_map_not_an_abstract_route(self):
        review = (FRONTEND / "ReviewPage.tsx").read_text(encoding="utf-8")
        locator = (FRONTEND / "ReviewLocatorMap.tsx").read_text(encoding="utf-8")
        self.assertIn("useSiteOverview", locator)
        self.assertIn("BitmapLayer", locator)
        self.assertIn("desaturate: 1", locator)
        self.assertIn("场地位置图加载失败", locator)
        self.assertIn("locationMapReady", review)
        self.assertIn("onReadyChange={setLocationMapReady}", review)

    def test_deferred_review_is_not_presented_as_completed(self):
        app = (FRONTEND / "App.tsx").read_text(encoding="utf-8")
        review = (FRONTEND / "ReviewPage.tsx").read_text(encoding="utf-8")
        self.assertIn("snapshot.review.summary.deferred === 0", app)
        self.assertIn("reviewAttentionCount", app)
        self.assertIn("还有 {summary.deferred} 处需要现场确认", review)
        self.assertIn("onReopen(firstDeferred.taskId)", review)

    def test_review_keeps_object_and_access_reasoning_in_named_batches(self):
        review = (FRONTEND / "ReviewPage.tsx").read_text(encoding="utf-8")
        self.assertIn('isObjectReview ? "核对动静几何" : "确认禁入范围"', review)
        self.assertIn("summary.pendingByKind[task.kind]", review)
        self.assertIn("先看现场位置图中的紫色高亮", review)

    def test_each_review_task_starts_at_its_title(self):
        review = (FRONTEND / "ReviewPage.tsx").read_text(encoding="utf-8")
        self.assertIn("decisionPanelRef", review)
        self.assertIn("decisionPanelRef.current.scrollTop = 0", review)
        self.assertIn("ref={decisionPanelRef}", review)

    def test_last_completed_field_decision_can_still_be_reopened(self):
        review = (FRONTEND / "ReviewPage.tsx").read_text(encoding="utf-8")
        self.assertIn("修改最后一条判断", review)
        self.assertIn("onReopen(summary.lastDecidedTaskId!)", review)

    def test_review_primary_view_asks_one_plain_question_without_raw_coordinates(self):
        review = (FRONTEND / "ReviewPage.tsx").read_text(encoding="utf-8")
        location = (FRONTEND / "reviewLocation.ts").read_text(encoding="utf-8")
        self.assertIn("<h1>{task.question}</h1>", review)
        self.assertIn("从路线起点往前约", review)
        self.assertNotIn("task.mapCenter[0].toFixed", review)
        self.assertIn("locateAlongRoute", location)
        self.assertIn("<details className=\"review-details\">", review)
        self.assertLess(review.index('className="decision-buttons"'), review.index("为什么系统会问这一条"))

    def test_capture_review_has_a_real_exit_for_incomplete_and_complete_data(self):
        source = (FRONTEND / "CapturePage.tsx").read_text(encoding="utf-8")
        self.assertIn('snapshot.state === "capture_review"', source)
        self.assertIn('/api/v1/session/resume', source)
        self.assertIn('/api/v1/session/ready-to-build', source)

    def test_sealed_capture_switches_to_the_live_mapping_factory_dashboard(self):
        capture = (FRONTEND / "CapturePage.tsx").read_text(encoding="utf-8")
        factory = (FRONTEND / "MappingFactoryPanel.tsx").read_text(encoding="utf-8")
        self.assertIn("<MappingFactoryPanel snapshot={snapshot}", capture)
        self.assertIn("页面会自动刷新", factory)
        self.assertIn("地图整体过于稀疏", factory)
        self.assertIn("quality.reportUrl", factory)
        self.assertIn("quality?.events", factory)
        self.assertNotIn("dangerouslySetInnerHTML", factory)

    def test_capture_status_does_not_present_stale_motion_or_color_only_health(self):
        source = (FRONTEND / "CapturePage.tsx").read_text(encoding="utf-8")
        self.assertIn("healthStateLabels", source)
        self.assertIn('fault: "异常"', source)
        self.assertIn("scanIsFresh", source)
        self.assertIn('summary.lastSpeedMps.toFixed(2) : "--"', source)

    def test_capture_pause_and_demo_steps_cannot_bypass_the_delivery_state_machine(self):
        app = (FRONTEND / "App.tsx").read_text(encoding="utf-8")
        capture = (FRONTEND / "CapturePage.tsx").read_text(encoding="utf-8")
        self.assertIn('snapshot.state === "ready_to_build"', app)
        self.assertIn("采集已暂停，请停在原地", capture)
        self.assertIn("/api/v1/demo/complete-capture", capture)
        self.assertIn("sealed && reviewMapExists", capture)

    def test_new_site_first_walk_is_not_shown_as_fake_coverage(self):
        page = (FRONTEND / "CapturePage.tsx").read_text(encoding="utf-8")
        map_source = (FRONTEND / "CaptureMap.tsx").read_text(encoding="utf-8")
        self.assertIn("targetMode,", page)
        self.assertIn('"discover_route"', page)
        self.assertIn("第一遍走完", page)
        self.assertIn('type === "route_discovery"', map_source)
        self.assertIn("discoveringRoute ? [] : snapshot.coverage.cells", map_source)
        self.assertIn("第一遍不判断哪里采够", map_source)
        self.assertIn("Math.log2(245 / span)", map_source)
        self.assertIn("Math.max(-4", map_source)
        self.assertIn("route-discovery-${route.length}", map_source)

    def test_operator_follows_a_gated_delivery_flow_instead_of_free_navigation(self):
        source = (FRONTEND / "App.tsx").read_text(encoding="utf-8")
        self.assertIn('label: "设备标定"', source)
        self.assertIn('label: "采集与制图"', source)
        self.assertIn('label: "核对现场事实"', source)
        self.assertIn('label: "路线与发布"', source)
        self.assertIn("disabled={!step.unlocked}", source)
        self.assertIn("snapshot.review.summary.pending === 0", source)
        self.assertIn("calibrationComplete", source)

    def test_mount_calibration_is_operated_from_the_console_not_chat(self):
        source = (FRONTEND / "CalibrationPage.tsx").read_text(encoding="utf-8")
        app = (FRONTEND / "App.tsx").read_text(encoding="utf-8")
        self.assertIn("/api/v1/calibration/start", source)
        self.assertIn("/api/v1/calibration/arm", source)
        self.assertIn("/api/v1/calibration/cancel", source)
        self.assertIn("机器狗已经站稳", source)
        self.assertIn("现场安全", source)
        self.assertIn("低速走 2～4 米", source)
        self.assertIn("无需点击结束", source)
        self.assertIn("运动采集只负责确认雷达朝向", source)
        self.assertIn("不能用走路轨迹猜安装高度", source)
        self.assertIn('page === "calibration"', app)
        self.assertIn("标定后台已连接", app)

    def test_robot_activation_is_plain_language_confirmed_and_never_auto_retried(self):
        route = (FRONTEND / "RoutePage.tsx").read_text(encoding="utf-8")
        app = (FRONTEND / "App.tsx").read_text(encoding="utf-8")
        self.assertIn("机器狗已停在平坦、安全的区域", route)
        self.assertIn("stationaryConfirmed", route)
        self.assertIn("系统不会自行反复下发", route)
        self.assertIn("snapshot.console.releaseCalibration.robotId", route)
        self.assertIn('/api/v1/release/activate', app)
        self.assertIn("静态零运动检查已通过", route)


if __name__ == "__main__":
    unittest.main()
