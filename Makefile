# Webots vision autopilot - quick start / verification
#
# Common:
#   make check        compile + unit tests
#   make smoke        headless server + Webots smoke run, prints metrics
#   make regression   record 400 frames + replay golden comparison
#   make demo         start server + Webots GUI in one command
#
# Override variables on the command line, e.g.:
#   make demo SPEED=8
#   make server SPEED=5
#   make webots MODE=fast
#   make fault FAULT=black FAULT_AFTER=5 FAULT_DURATION=4
#   make replay RUN=server/artifacts/run_20261124-173222

.DEFAULT_GOAL := help

# Pick an interpreter that actually has the runtime deps: numpy for the server,
# cv2 for the Webots client. Falling back to plain `python3` keeps the old
# behaviour when nothing else is installed. Override with `make PYTHON=...`.
PYTHON      ?= $(shell found=; \
                 for p in python3 /opt/homebrew/bin/python3 /usr/bin/python3; do \
                   if $$p -c "import numpy, cv2" >/dev/null 2>&1; then found=$$p; break; fi; \
                 done; echo $${found:-python3})
WEBOTS_HOME ?= /Applications/Webots.app/Contents
WEBOTS      ?= $(WEBOTS_HOME)/MacOS/webots
WORLD       ?= client/worlds/track.wbt
OBSTACLE_WORLD ?= client/worlds/track_obstacle.wbt
OBSTACLE_SCENARIO ?= track/scenarios/e31_static.json
AVOID_WORLD ?= client/worlds/track_obstacle_avoid.wbt
AVOID_SCENARIO ?= track/scenarios/e32_static_avoid.json
FOLLOW_WORLD ?= client/worlds/track_dynamic_lead.wbt
FOLLOW_SCENARIO ?= track/scenarios/e33_dynamic_lead.json
RADAR       ?=
MAX_SIM     ?=
HOST        ?= 127.0.0.1
PORT        ?= 8765
WEBOTS_PORT ?= 1371
SPEED       ?= 5
STEER       ?= 0.0
MODE        ?= realtime
RECORD_MAX  ?= 400
REG_SECONDS ?= 12
SMOKE_SECONDS ?= 12
OBSTACLE_SECONDS ?= 15
AVOID_SECONDS ?= 22
FOLLOW_SECONDS ?= 26
FAULT       ?= black
FAULT_AFTER ?= 5
FAULT_DURATION ?= 4
FAULT_SEVERITY ?= 0.5
FAULT_SIDE  ?= right
FAULT_PERIOD ?= 20
SERVER_LOG  ?= /tmp/vision-autopilot-server.log
SERVER_EXTRA ?=
WEBOTS_LOG  ?= /tmp/vision-autopilot-webots.log
TIMEOUT     ?= $(shell command -v timeout 2>/dev/null || command -v gtimeout 2>/dev/null)
RUN         ?= $(shell ls -dt server/artifacts/run_*/replay_report.json 2>/dev/null | head -1 | xargs -n1 dirname 2>/dev/null)
AUDIT_RUN   ?= $(shell ls -dt server/artifacts/run_* 2>/dev/null | head -1)
AUDIT_OUT   ?=
SR_RUN      ?= $(shell ls -dt server/artifacts/run_* 2>/dev/null | head -1)
SR_PORT     ?= 8000
SR_ROAD     ?= sensor
SR_SECONDS  ?= 180
SR_LAPS     ?= 1
SR_STALL    ?= 8
SR_MAX_SIM  ?= 240
SR_LANE_SEARCH ?= 0.75
SR_OVERLAY_EVERY ?= 2
SR_WORLD    ?= client/worlds/track.wbt
SR_PICK     ?= $(PYTHON) server/tools/sr_pick_run.py

.PHONY: help deps compile test check gen-track gen-obstacle gen-avoid gen-follow \
        server server-manual fault record webots webots-fast demo demo-obstacle \
        demo-avoid demo-follow demo-radar smoke smoke-obstacle smoke-avoid \
        smoke-follow smoke-radar \
        regression regression-avoid regression-follow regression-radar \
        verify replay artifacts perception-audit \
        sr-export sr-view sr-demo sr-record sr-play assets clean clean-artifacts

help:
	@echo "Webots vision autopilot"
	@echo ""
	@echo "  SR 场景（两步）"
	@echo "  make sr-record         Webots 里录到 $(SR_LAPS) 圈或停车 $(SR_STALL)s（硬上限 $(SR_SECONDS)s，SR_LANE_SEARCH=$(SR_LANE_SEARCH)），含四路环视 BEV，产物在 server/artifacts"
	@echo "  make sr-play           导出最新 run 并在 :$(SR_PORT) 起 viewer（SR_ROAD=sensor|map）"
	@echo ""
	@echo "  make check             py_compile + unit tests"
	@echo "  make smoke             headless server+Webots ~12 s, prints metrics"
	@echo "  make smoke-obstacle    static cone/car scenario, checks obstacle stop"
	@echo "  make smoke-avoid       static car + empty adjacent lane, checks lane-change avoidance"
	@echo "  make smoke-follow      dynamic lead car, checks follow/stop/resume"
	@echo "  make gen-obstacle      regenerate $(OBSTACLE_WORLD)"
	@echo "  make gen-avoid         regenerate $(AVOID_WORLD)"
	@echo "  make gen-follow        regenerate $(FOLLOW_WORLD)"
	@echo "  make demo-obstacle     server + Webots GUI with static obstacles"
	@echo "  make demo-avoid        server + Webots GUI with empty-scene avoidance"
	@echo "  make demo-follow       server + Webots GUI with a dynamic lead car"
	@echo "  make demo-radar        same, with radar+camera fusion (--radar)"
	@echo "  make smoke-radar       RADAR=1 follow smoke (radar frames required)"
	@echo "  make regression-radar  RADAR=1 record + golden replay with radar"
	@echo "  make regression        record 400 frames + replay golden comparison"
	@echo "  make regression-avoid  400-frame empty-scene avoidance replay"
	@echo "  make regression-follow 400-frame dynamic lead-follow replay"
	@echo "  make verify            check + regression"
	@echo "  make demo              server (SPEED=$(SPEED)) + Webots GUI in one command"
	@echo "  make server            server only, foreground (SPEED=5)"
	@echo "  make server-manual     manual mode, STEER=0.0"
	@echo "  make webots            Webots GUI (MODE=realtime|fast)"
	@echo "  make webots-fast       Webots headless --batch --mode=fast"
	@echo "  make fault             FAULT=black FAULT_AFTER=5 FAULT_DURATION=4"
	@echo "  make record            server with --record-all --record-max 400"
	@echo "  make replay            replay latest verified run (or RUN=...)"
	@echo "  make perception-audit  quantify mono range/rate against scenario truth"
	@echo "  make sr-export         export a run to viewer_three/data (SR scene stream)"
	@echo "                         SR_ROAD=sensor rebuilds the road from perception (default);"
	@echo "                         SR_ROAD=map draws track.json instead; SR_SCORE=1 reports error"
	@echo "  make sr-view           serve viewer_three on :$(SR_PORT) (open printed URL)"
	@echo "  make sr-demo           export latest run + serve the three.js viewer"
	@echo "  make assets            fetch the Kit Cidade subset into assets/ (gitignored)"
	@echo "  make artifacts         show latest run directory"
	@echo "  make deps              pip install -r server/requirements.txt"
	@echo "  make clean             remove caches / Webots project metadata"
	@echo "  make clean-artifacts   remove server/artifacts (evidence!)"

deps:
	$(PYTHON) -m pip install -r server/requirements.txt

compile:
	@$(PYTHON) -m py_compile server/src/*.py server/src/perception/*.py \
		server/src/common/*.py server/src/control/*.py \
		server/src/decision/*.py server/src/eval/*.py \
		server/tools/*.py server/tests/*.py \
		client/controllers/autopilot/*.py client/controllers/lead_car/*.py tools/gen_track.py
	@echo "compile: OK"

test:
	@$(PYTHON) -m unittest discover -s server/tests -v

check: compile test
	@echo "check: OK"

gen-track:
	@$(PYTHON) tools/gen_track.py

gen-obstacle:
	@$(PYTHON) tools/gen_track.py --scenario $(OBSTACLE_SCENARIO) --out $(OBSTACLE_WORLD)

gen-avoid:
	@$(PYTHON) tools/gen_track.py --scenario $(AVOID_SCENARIO) --out $(AVOID_WORLD)

gen-follow:
	@$(PYTHON) tools/gen_track.py --scenario $(FOLLOW_SCENARIO) --out $(FOLLOW_WORLD)

server:
	@$(PYTHON) server/src/main.py --host $(HOST) --port $(PORT) --speed $(SPEED)

server-manual:
	@$(PYTHON) server/src/main.py --host $(HOST) --port $(PORT) --manual \
		--speed $(SPEED) --steer $(STEER)

fault:
	@$(PYTHON) server/src/main.py --host $(HOST) --port $(PORT) --speed $(SPEED) \
		--fault $(FAULT) --fault-after $(FAULT_AFTER) --fault-duration $(FAULT_DURATION) \
		--fault-severity $(FAULT_SEVERITY) --fault-side $(FAULT_SIDE) \
		--fault-period $(FAULT_PERIOD)

record:
	@echo "Start Webots in another terminal; frames go to server/artifacts/run_*"
	@$(PYTHON) server/src/main.py --host $(HOST) --port $(PORT) --speed $(SPEED) \
		--record-all --record-max $(RECORD_MAX)

webots:
	@WEBOTS_HOME=$(WEBOTS_HOME) $(WEBOTS) --mode=$(MODE) --stdout --stderr \
		--port=$(WEBOTS_PORT) $(WORLD)

webots-fast:
	@WEBOTS_HOME=$(WEBOTS_HOME) $(WEBOTS) --batch --mode=fast --stdout --stderr \
		--port=$(WEBOTS_PORT) $(WORLD)

demo-obstacle:
	@$(MAKE) demo WORLD=$(OBSTACLE_WORLD)

demo-avoid:
	@$(MAKE) demo WORLD=$(AVOID_WORLD) SERVER_EXTRA=--avoid

demo-follow:
	@$(MAKE) demo WORLD=$(FOLLOW_WORLD) SERVER_EXTRA=--follow

demo-radar:
	@$(MAKE) demo WORLD=$(FOLLOW_WORLD) SERVER_EXTRA="--follow --radar"

demo:
	@echo "server -> $(SERVER_LOG); Webots mode=$(MODE) speed=$(SPEED)"
	@$(PYTHON) server/src/main.py --host $(HOST) --port $(PORT) --speed $(SPEED) \
		$(SERVER_EXTRA) > $(SERVER_LOG) 2>&1 & \
	pid=$$!; trap 'kill $$pid 2>/dev/null' EXIT INT TERM; \
	sleep 2; \
	WEBOTS_HOME=$(WEBOTS_HOME) $(WEBOTS) --mode=$(MODE) --stdout --stderr \
		--port=$(WEBOTS_PORT) $(WORLD); \
	kill -TERM $$pid 2>/dev/null; wait $$pid 2>/dev/null || true; \
	echo "server log: $(SERVER_LOG)"

smoke:
	@test -n "$(TIMEOUT)" || { echo "timeout not found: brew install coreutils or set TIMEOUT=/path/to/timeout"; exit 1; }
	@echo "== headless smoke: server + Webots $(SMOKE_SECONDS)s =="
	@prev=$$(ls -dt server/artifacts/run_* 2>/dev/null | head -1); \
	$(PYTHON) server/src/main.py --host $(HOST) --port $(PORT) --speed $(SPEED) \
		--no-frames > $(SERVER_LOG) 2>&1 & \
	spid=$$!; trap 'kill $$spid 2>/dev/null' EXIT INT TERM; \
	sleep 2; \
	WEBOTS_HOME=$(WEBOTS_HOME) $(TIMEOUT) -k 5 $(SMOKE_SECONDS) $(WEBOTS) \
		--batch --mode=fast --stdout --stderr --port=$(WEBOTS_PORT) $(WORLD) \
		> $(WEBOTS_LOG) 2>&1 || true; \
	sleep 1; kill -TERM $$spid 2>/dev/null; wait $$spid 2>/dev/null || true; \
	RUN=$$(ls -dt server/artifacts/run_* 2>/dev/null | head -1); \
	test -n "$$RUN" && test "$$RUN" != "$$prev" || { echo "smoke: no new run"; exit 1; }; \
	echo "smoke run: $$RUN"; \
	$(PYTHON) -c "import json,sys; m=json.load(open('$$RUN/metrics.json')); \
gt=m.get('ground_truth') or {}; ok=m['frames']>100 and gt.get('laps',0)>0.05; \
print('SMOKE', 'PASS' if ok else 'FAIL', 'frames=%d laps=%.2f off_lane=%d' % \
(m['frames'], gt.get('laps',0.0), gt.get('off_lane_frames',0))); \
sys.exit(0 if ok else 1)"

smoke-obstacle:
	@test -n "$(TIMEOUT)" || { echo "timeout not found: brew install coreutils or set TIMEOUT=/path/to/timeout"; exit 1; }
	@echo "== obstacle smoke: server + Webots $(OBSTACLE_SECONDS)s =="
	@prev=$$(ls -dt server/artifacts/run_* 2>/dev/null | head -1); \
	$(PYTHON) server/src/main.py --host $(HOST) --port $(PORT) --speed $(SPEED) \
		--no-frames > $(SERVER_LOG) 2>&1 & \
	spid=$$!; trap 'kill $$spid 2>/dev/null' EXIT INT TERM; \
	sleep 2; \
	WEBOTS_HOME=$(WEBOTS_HOME) $(TIMEOUT) -k 5 $(OBSTACLE_SECONDS) $(WEBOTS) \
		--batch --mode=fast --stdout --stderr --port=$(WEBOTS_PORT) $(OBSTACLE_WORLD) \
		> $(WEBOTS_LOG) 2>&1 || true; \
	sleep 1; kill -TERM $$spid 2>/dev/null; wait $$spid 2>/dev/null || true; \
	RUN=$$(ls -dt server/artifacts/run_* 2>/dev/null | head -1); \
	test -n "$$RUN" && test "$$RUN" != "$$prev" || { echo "smoke-obstacle: no new run"; exit 1; }; \
	echo "obstacle run: $$RUN"; \
	$(PYTHON) -c "import json,sys; m=json.load(open('$$RUN/metrics.json')); \
gt=m.get('ground_truth') or {}; obs=m.get('obstacles') or {}; \
ok=m['frames']>100 and obs.get('frames',0)>0 and obs.get('stop_frames',0)>0 \
and gt.get('off_lane_frames',0)==0; \
print('SMOKE-OBSTACLE', 'PASS' if ok else 'FAIL', 'frames=%d stop=%d car=%s cone=%s off_lane=%d' % \
(m['frames'], obs.get('stop_frames',0), (obs.get('counts') or {}).get('car',0), \
(obs.get('counts') or {}).get('cone',0), gt.get('off_lane_frames',0))); \
sys.exit(0 if ok else 1)"

smoke-avoid:
	@test -n "$(TIMEOUT)" || { echo "timeout not found: brew install coreutils or set TIMEOUT=/path/to/timeout"; exit 1; }
	@echo "== avoidance smoke: server + Webots $(AVOID_SECONDS)s =="
	@prev=$$(ls -dt server/artifacts/run_* 2>/dev/null | head -1); \
	$(PYTHON) server/src/main.py --host $(HOST) --port $(PORT) --speed $(SPEED) \
		--avoid --no-frames > $(SERVER_LOG) 2>&1 & \
	spid=$$!; trap 'kill $$spid 2>/dev/null' EXIT INT TERM; \
	sleep 2; \
	WEBOTS_HOME=$(WEBOTS_HOME) $(TIMEOUT) -k 5 $(AVOID_SECONDS) $(WEBOTS) \
		--batch --mode=fast --stdout --stderr --port=$(WEBOTS_PORT) $(AVOID_WORLD) \
		> $(WEBOTS_LOG) 2>&1 || true; \
	sleep 1; kill -TERM $$spid 2>/dev/null; wait $$spid 2>/dev/null || true; \
	RUN=$$(ls -dt server/artifacts/run_* 2>/dev/null | head -1); \
	test -n "$$RUN" && test "$$RUN" != "$$prev" || { echo "smoke-avoid: no new run"; exit 1; }; \
	echo "avoidance run: $$RUN"; \
	$(PYTHON) -c "import json,sys; m=json.load(open('$$RUN/metrics.json')); \
gt=m.get('ground_truth') or {}; obs=m.get('obstacles') or {}; av=m.get('avoidance') or {}; \
ok=m['frames']>100 and obs.get('frames',0)>0 and av.get('starts',0)>0 \
and av.get('passes',0)>0 and av.get('completes',0)>0 and av.get('max_offset_m',0)>=3.0 \
and obs.get('close_lateral_min_m',0)>1.8 \
and gt.get('off_road_frames',0)==0 and gt.get('laps',0)>0.05; \
print('SMOKE-AVOID', 'PASS' if ok else 'FAIL', 'frames=%d starts=%d passes=%d completes=%d offset=%.2f close_lat=%.2f off_lane=%d off_road=%d' % \
(m['frames'], av.get('starts',0), av.get('passes',0), av.get('completes',0), av.get('max_offset_m',0.0), obs.get('close_lateral_min_m',0.0), \
gt.get('off_lane_frames',0), gt.get('off_road_frames',0))); \
sys.exit(0 if ok else 1)"

smoke-follow:
	@test -n "$(TIMEOUT)" || { echo "timeout not found: brew install coreutils or set TIMEOUT=/path/to/timeout"; exit 1; }
	@echo "== lead-follow smoke: server + Webots $(FOLLOW_SECONDS)s =="
	@prev=$$(ls -dt server/artifacts/run_* 2>/dev/null | head -1); \
	$(PYTHON) server/src/main.py --host $(HOST) --port $(PORT) --speed $(SPEED) \
		--follow $(if $(RADAR),--radar) --no-frames \
		$(if $(MAX_SIM),--max-sim-seconds $(MAX_SIM)) > $(SERVER_LOG) 2>&1 & \
	spid=$$!; trap 'kill $$spid 2>/dev/null' EXIT INT TERM; \
	sleep 2; \
	WEBOTS_HOME=$(WEBOTS_HOME) $(TIMEOUT) -k 5 $(FOLLOW_SECONDS) $(WEBOTS) \
		--batch --mode=fast --stdout --stderr --port=$(WEBOTS_PORT) $(FOLLOW_WORLD) \
		> $(WEBOTS_LOG) 2>&1 || true; \
	sleep 1; kill -TERM $$spid 2>/dev/null; wait $$spid 2>/dev/null || true; \
	RUN=$$(ls -dt server/artifacts/run_* 2>/dev/null | head -1); \
	test -n "$$RUN" && test "$$RUN" != "$$prev" || { echo "smoke-follow: no new run"; exit 1; }; \
	echo "follow run: $$RUN"; \
	$(PYTHON) -c "import json,sys; m=json.load(open('$$RUN/metrics.json')); \
gt=m.get('ground_truth') or {}; obs=m.get('obstacles') or {}; fol=m.get('following') or {}; \
rad=m.get('radar') or {}; want=$(if $(RADAR),1,0); \
ok=m['frames']>100 and obs.get('frames',0)>0 and fol.get('leader_frames',0)>0 \
and fol.get('frames',0)>0 and fol.get('holds',0)>0 and fol.get('stop_frames',0)>0 \
and fol.get('resumes',0)>0 and (fol.get('min_gap_m') or 0)>8.0 \
and (fol.get('lead_speed_max_mps') or 0)>2.0 and m['modes'].get('follow',0)>0 \
and (not want or (rad.get('frames',0)>0 and rad.get('matched_frames',0)>0)) \
and gt.get('off_lane_frames',0)==0 and gt.get('off_road_frames',0)==0 \
and gt.get('laps',0)>0.05; \
print('SMOKE-FOLLOW', 'PASS' if ok else 'FAIL', 'frames=%d leader=%d hold=%d stop=%d resume=%d gap=%.2f lead_v=%.2f laps=%.2f off_lane=%d radar=%d' % \
(m['frames'], fol.get('leader_frames',0), fol.get('holds',0), fol.get('stop_frames',0), fol.get('resumes',0), \
fol.get('min_gap_m') or 0.0, fol.get('lead_speed_max_mps') or 0.0, gt.get('laps',0.0), gt.get('off_lane_frames',0), rad.get('frames',0))); \
sys.exit(0 if ok else 1)"

regression:
	@test -n "$(TIMEOUT)" || { echo "timeout not found: brew install coreutils or set TIMEOUT=/path/to/timeout"; exit 1; }
	@echo "== record $(RECORD_MAX) frames + replay golden =="
	@prev=$$(ls -dt server/artifacts/run_* 2>/dev/null | head -1); \
	$(PYTHON) server/src/main.py --host $(HOST) --port $(PORT) --speed 5 \
		--record-all --record-max $(RECORD_MAX) --no-preview > $(SERVER_LOG) 2>&1 & \
	spid=$$!; trap 'kill $$spid 2>/dev/null' EXIT INT TERM; \
	sleep 2; \
	WEBOTS_HOME=$(WEBOTS_HOME) $(TIMEOUT) -k 5 $(REG_SECONDS) $(WEBOTS) \
		--batch --mode=fast --stdout --stderr --port=$(WEBOTS_PORT) $(WORLD) \
		> $(WEBOTS_LOG) 2>&1 || true; \
	sleep 1; kill -TERM $$spid 2>/dev/null; wait $$spid 2>/dev/null || true; \
	RUN=$$(ls -dt server/artifacts/run_* 2>/dev/null | head -1); \
	test -n "$$RUN" && test "$$RUN" != "$$prev" || { echo "regression: no new run"; exit 1; }; \
	echo "record run: $$RUN"; \
	$(PYTHON) server/tools/replay.py --run $$RUN

regression-avoid:
	@test -n "$(TIMEOUT)" || { echo "timeout not found: brew install coreutils or set TIMEOUT=/path/to/timeout"; exit 1; }
	@echo "== record $(RECORD_MAX) avoidance frames + replay golden =="
	@prev=$$(ls -dt server/artifacts/run_* 2>/dev/null | head -1); \
	$(PYTHON) server/src/main.py --host $(HOST) --port $(PORT) --speed 5 \
		--avoid --record-all --record-max $(RECORD_MAX) --no-preview \
		> $(SERVER_LOG) 2>&1 & \
	spid=$$!; trap 'kill $$spid 2>/dev/null' EXIT INT TERM; \
	sleep 2; \
	WEBOTS_HOME=$(WEBOTS_HOME) $(TIMEOUT) -k 5 $(AVOID_SECONDS) $(WEBOTS) \
		--batch --mode=fast --stdout --stderr --port=$(WEBOTS_PORT) $(AVOID_WORLD) \
		> $(WEBOTS_LOG) 2>&1 || true; \
	sleep 1; kill -TERM $$spid 2>/dev/null; wait $$spid 2>/dev/null || true; \
	RUN=$$(ls -dt server/artifacts/run_* 2>/dev/null | head -1); \
	test -n "$$RUN" && test "$$RUN" != "$$prev" || { echo "regression-avoid: no new run"; exit 1; }; \
	echo "record run: $$RUN"; \
	$(PYTHON) server/tools/replay.py --run $$RUN --avoid

regression-follow:
	@test -n "$(TIMEOUT)" || { echo "timeout not found: brew install coreutils or set TIMEOUT=/path/to/timeout"; exit 1; }
	@echo "== record $(RECORD_MAX) lead-follow frames + replay golden =="
	@prev=$$(ls -dt server/artifacts/run_* 2>/dev/null | head -1); \
	$(PYTHON) server/src/main.py --host $(HOST) --port $(PORT) --speed 5 \
		--follow $(if $(RADAR),--radar) --record-all --record-max $(RECORD_MAX) --no-preview \
		> $(SERVER_LOG) 2>&1 & \
	spid=$$!; trap 'kill $$spid 2>/dev/null' EXIT INT TERM; \
	sleep 2; \
	WEBOTS_HOME=$(WEBOTS_HOME) $(TIMEOUT) -k 5 $(FOLLOW_SECONDS) $(WEBOTS) \
		--batch --mode=fast --stdout --stderr --port=$(WEBOTS_PORT) $(FOLLOW_WORLD) \
		> $(WEBOTS_LOG) 2>&1 || true; \
	sleep 1; kill -TERM $$spid 2>/dev/null; wait $$spid 2>/dev/null || true; \
	RUN=$$(ls -dt server/artifacts/run_* 2>/dev/null | head -1); \
	test -n "$$RUN" && test "$$RUN" != "$$prev" || { echo "regression-follow: no new run"; exit 1; }; \
	echo "record run: $$RUN"; \
	$(PYTHON) server/tools/replay.py --run $$RUN --follow $(if $(RADAR),--radar)

smoke-radar:
	@$(MAKE) smoke-follow RADAR=1 MAX_SIM=26

regression-radar:
	@$(MAKE) regression-follow RADAR=1

verify: check regression
	@echo "verify: OK"

replay:
	@test -n "$(RUN)" || { echo "no replay_report.json found; pass RUN=server/artifacts/run_..."; exit 1; }
	@$(PYTHON) server/tools/replay.py --run $(RUN)

perception-audit:
	@test -n "$(AUDIT_RUN)" || { echo "no run found; pass AUDIT_RUN=server/artifacts/run_..."; exit 1; }
	@$(PYTHON) server/tools/perception_audit.py --run $(AUDIT_RUN) \
		$(if $(AUDIT_OUT),--out $(AUDIT_OUT),)

sr-export:
	@test -n "$(SR_RUN)" || { echo "no run found; pass SR_RUN=server/artifacts/run_..."; exit 1; }
	@$(PYTHON) server/tools/sr_scene_export.py --run $(SR_RUN) --road $(SR_ROAD) \
		$(if $(SR_SCORE),--score,)

sr-view:
	@test -n "$(SR_RUN)" || { echo "no run found; pass SR_RUN=server/artifacts/run_..."; exit 1; }
	@echo "open http://localhost:$(SR_PORT)/?scene=data/$(notdir $(SR_RUN))/scene.json"
	@$(PYTHON) -m http.server -d viewer_three $(SR_PORT)

sr-demo: sr-export
	@$(MAKE) sr-view

# --- SR scene, two steps: record in Webots, then play in the browser --------
# `sr-record` leaves a run in server/artifacts; `sr-play` exports whatever is
# newest and serves it. No SR_RUN, no SR_ROAD, no PYTHON needed.
sr-record:
	@echo "== SR record: $(SR_WORLD), lap $(SR_LAPS), stall $(SR_STALL)s, cap $(SR_SECONDS)s =="
	@$(PYTHON) server/src/main.py --speed $(SPEED) --no-obstacle \
		--lane-search-half-width $(SR_LANE_SEARCH) \
		--overlay-every $(SR_OVERLAY_EVERY) \
		--max-laps $(SR_LAPS) --stall-seconds $(SR_STALL) \
		--max-sim-seconds $(SR_MAX_SIM) > $(SERVER_LOG) 2>&1 & \
	spid=$$!; \
	sleep 2; \
	PATH="$(dir $(PYTHON)):$$PATH" WEBOTS_HOME=$(WEBOTS_HOME) \
		$(TIMEOUT) -k 5 $(SR_SECONDS) $(WEBOTS) \
		--batch --mode=fast --stdout --stderr --port=$(WEBOTS_PORT) $(SR_WORLD) \
		> $(WEBOTS_LOG) 2>&1 & \
	wpid=$$!; \
	trap 'kill -TERM $$spid $$wpid 2>/dev/null' EXIT INT TERM; \
	n=0; \
	while kill -0 $$spid 2>/dev/null && kill -0 $$wpid 2>/dev/null \
		&& [ $$n -lt $(SR_SECONDS) ]; do sleep 1; n=$$((n+1)); done; \
	kill -TERM $$spid $$wpid 2>/dev/null || true; \
	wait $$spid 2>/dev/null || true; wait $$wpid 2>/dev/null || true
	@run=$$(ls -dt server/artifacts/run_* | head -1); \
	  printf 'run:    %s\nframes: %s\n' "$$run" "$$(wc -l < $$run/control.jsonl | tr -d ' ')"; \
	  echo "next:   make sr-play"

sr-play:
	@run=$(if $(filter command line environment override,$(origin SR_RUN)),$(SR_RUN),); \
	  if [ -z "$$run" ]; then run=$$($(SR_PICK) --world $(notdir $(SR_WORLD))); fi; \
	  test -n "$$run" || { echo "no run yet: run 'make sr-record' first"; exit 1; }; \
	  echo "run:    $$run"; \
	  $(PYTHON) server/tools/sr_scene_export.py --run $$run --road $(SR_ROAD)
	@echo ""
	@echo "viewer: http://localhost:$(SR_PORT)/  (Ctrl-C to stop)"
	@$(PYTHON) -m http.server -d viewer_three $(SR_PORT)

assets:
	@$(PYTHON) tools/fetch_kit_assets.py

artifacts:
	@ls -dt server/artifacts/run_* 2>/dev/null | head -1 || echo "no artifacts yet"

clean:
	@find . -path './.git' -prune -o -name '__pycache__' -type d -prune -exec rm -rf {} +
	@find . -name '*.pyc' -delete
	@find . -name '*.wbproj' -delete
	@find . -name '*.wbproj.bak' -delete
	@echo "clean: OK"

clean-artifacts:
	@echo "removing server/artifacts (runs, frames, overlays)"
	@rm -rf server/artifacts
	@echo "clean-artifacts: OK"
