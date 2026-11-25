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

PYTHON      ?= python3
WEBOTS_HOME ?= /Applications/Webots.app/Contents
WEBOTS      ?= $(WEBOTS_HOME)/MacOS/webots
WORLD       ?= client/worlds/track.wbt
OBSTACLE_WORLD ?= client/worlds/track_obstacle.wbt
OBSTACLE_SCENARIO ?= track/scenarios/e31_static.json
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
FAULT       ?= black
FAULT_AFTER ?= 5
FAULT_DURATION ?= 4
FAULT_SEVERITY ?= 0.5
FAULT_SIDE  ?= right
FAULT_PERIOD ?= 20
SERVER_LOG  ?= /tmp/vision-autopilot-server.log
WEBOTS_LOG  ?= /tmp/vision-autopilot-webots.log
TIMEOUT     ?= $(shell command -v timeout 2>/dev/null || command -v gtimeout 2>/dev/null)
RUN         ?= $(shell ls -dt server/artifacts/run_*/replay_report.json 2>/dev/null | head -1 | xargs -n1 dirname 2>/dev/null)

.PHONY: help deps compile test check gen-track gen-obstacle server server-manual fault record \
        webots webots-fast demo demo-obstacle smoke smoke-obstacle regression verify replay artifacts \
        clean clean-artifacts

help:
	@echo "Webots vision autopilot"
	@echo ""
	@echo "  make check             py_compile + 71 unit tests"
	@echo "  make smoke             headless server+Webots ~12 s, prints metrics"
	@echo "  make smoke-obstacle    static cone/car scenario, checks obstacle stop"
	@echo "  make gen-obstacle      regenerate $(OBSTACLE_WORLD)"
	@echo "  make demo-obstacle     server + Webots GUI with static obstacles"
	@echo "  make regression        record 400 frames + replay golden comparison"
	@echo "  make verify            check + regression"
	@echo "  make demo              server (SPEED=$(SPEED)) + Webots GUI in one command"
	@echo "  make server            server only, foreground (SPEED=5)"
	@echo "  make server-manual     manual mode, STEER=0.0"
	@echo "  make webots            Webots GUI (MODE=realtime|fast)"
	@echo "  make webots-fast       Webots headless --batch --mode=fast"
	@echo "  make fault             FAULT=black FAULT_AFTER=5 FAULT_DURATION=4"
	@echo "  make record            server with --record-all --record-max 400"
	@echo "  make replay            replay latest verified run (or RUN=...)"
	@echo "  make artifacts         show latest run directory"
	@echo "  make deps              pip install -r server/requirements.txt"
	@echo "  make clean             remove caches / Webots project metadata"
	@echo "  make clean-artifacts   remove server/artifacts (evidence!)"

deps:
	$(PYTHON) -m pip install -r server/requirements.txt

compile:
	@$(PYTHON) -m py_compile server/src/*.py server/src/perception/*.py \
		server/src/policy/*.py server/tools/*.py server/tests/*.py \
		client/controllers/autopilot/*.py tools/gen_track.py
	@echo "compile: OK"

test:
	@$(PYTHON) -m unittest discover -s server/tests -v

check: compile test
	@echo "check: OK"

gen-track:
	@$(PYTHON) tools/gen_track.py

gen-obstacle:
	@$(PYTHON) tools/gen_track.py --scenario $(OBSTACLE_SCENARIO) --out $(OBSTACLE_WORLD)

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

demo:
	@echo "server -> $(SERVER_LOG); Webots mode=$(MODE) speed=$(SPEED)"
	@$(PYTHON) server/src/main.py --host $(HOST) --port $(PORT) --speed $(SPEED) \
		> $(SERVER_LOG) 2>&1 & \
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
	WEBOTS_HOME=$(WEBOTS_HOME) $(TIMEOUT) $(SMOKE_SECONDS) $(WEBOTS) \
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
	WEBOTS_HOME=$(WEBOTS_HOME) $(TIMEOUT) $(OBSTACLE_SECONDS) $(WEBOTS) \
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

regression:
	@test -n "$(TIMEOUT)" || { echo "timeout not found: brew install coreutils or set TIMEOUT=/path/to/timeout"; exit 1; }
	@echo "== record $(RECORD_MAX) frames + replay golden =="
	@prev=$$(ls -dt server/artifacts/run_* 2>/dev/null | head -1); \
	$(PYTHON) server/src/main.py --host $(HOST) --port $(PORT) --speed 5 \
		--record-all --record-max $(RECORD_MAX) --no-preview > $(SERVER_LOG) 2>&1 & \
	spid=$$!; trap 'kill $$spid 2>/dev/null' EXIT INT TERM; \
	sleep 2; \
	WEBOTS_HOME=$(WEBOTS_HOME) $(TIMEOUT) $(REG_SECONDS) $(WEBOTS) \
		--batch --mode=fast --stdout --stderr --port=$(WEBOTS_PORT) $(WORLD) \
		> $(WEBOTS_LOG) 2>&1 || true; \
	sleep 1; kill -TERM $$spid 2>/dev/null; wait $$spid 2>/dev/null || true; \
	RUN=$$(ls -dt server/artifacts/run_* 2>/dev/null | head -1); \
	test -n "$$RUN" && test "$$RUN" != "$$prev" || { echo "regression: no new run"; exit 1; }; \
	echo "record run: $$RUN"; \
	$(PYTHON) server/tools/replay.py --run $$RUN

verify: check regression
	@echo "verify: OK"

replay:
	@test -n "$(RUN)" || { echo "no replay_report.json found; pass RUN=server/artifacts/run_..."; exit 1; }
	@$(PYTHON) server/tools/replay.py --run $(RUN)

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
