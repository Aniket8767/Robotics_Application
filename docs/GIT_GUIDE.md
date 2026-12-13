# Git and GitHub guide

Nothing has been pushed anywhere and no commits were made for you. These are the steps to do it yourself.

## 1. One-time setup (PowerShell)

```powershell
git config --global user.name  "Your Name"
git config --global user.email "you@example.com"
git config --global core.autocrlf input      # keep LF line endings in the repo (needed for entrypoint.sh)
```

## 2. Create the local repository

```powershell
cd robotics_application
git init -b main
git status          # .venv, __pycache__, build/ etc. must NOT appear (see .gitignore)
```

## 3. Suggested commit history (small, meaningful steps)

Make commits as you study each part. This gives an honest, readable history:

```powershell
git add .gitignore .gitattributes README.md iodd/
git commit -m "chore: project skeleton, provided IODD file and ignore rules"

git add robotics_app/__init__.py robotics_app/iodd_parser.py tests/conftest.py tests/test_iodd_parser.py
git commit -m "feat(iodd): parse process data and parameters dynamically from the IODD XML"

git add robotics_app/gripper_model.py robotics_app/gripper_bridge.py robotics_app/mqtt_client.py robotics_app/gripper_client.py tests/test_gripper.py
git commit -m "feat(gripper): simulated TG-200 with travel delays, conflict handling and MQTT bridge"

git add robotics_app/ur5e_kinematics.py tests/test_kinematics.py
git commit -m "feat(kinematics): analytic UR5e IK verified against the ur_description URDF chain"

git add robotics_app/detection.py robotics_app/vision_scene.py tests/test_vision.py
git commit -m "feat(vision): simulated detections, TF transform and confidence/reach filtering"

git add robotics_app/pick_place_logic.py tests/test_pick_place.py
git commit -m "feat(pick-place): sequence state machine with missed-grasp retry and safe abort"

git add robotics_app/settings.py robotics_app/ros_helpers.py robotics_app/ur5e_arm.py robotics_app/*_node.py config/ launch/ package.xml setup.py setup.cfg resource/
git commit -m "feat(ros): three ROS 2 Lyrical nodes, launch file and UR5e mock-hardware simulation"

git add Dockerfile docker-compose.yml .dockerignore scripts/ requirements.txt
git commit -m "build: multi-stage Lyrical image, test gate, one-command compose and clean shutdown"

git add tests/test_system.py web/ docs/
git commit -m "docs: architecture, MQTT spec, walkthrough, interview prep; system tests; dashboard"
```

## 4. Push to a public GitHub repository

1. On github.com: **New repository** → name e.g. `ur5e-iodd-pick-place` → **Public** → do **not** add a README
   (you already have one) → Create.
2. Then:

```powershell
git remote add origin https://github.com/<your-user>/ur5e-iodd-pick-place.git
git push -u origin main
```

When asked for a password, use a **Personal Access Token** (GitHub → Settings → Developer settings → Tokens),
or sign in through the Git Credential Manager window.

## 5. Record the push history (required by the brief)

The brief says *"History of your gitpush shall be recorded in a .txt file."* After pushing, generate the real
history from Git itself (never type it by hand):

```powershell
git log --date=iso --pretty=format:"%h | %ad | %an | %s" > GIT_PUSH_HISTORY.txt
git reflog show origin/main --date=iso >> GIT_PUSH_HISTORY.txt
git add GIT_PUSH_HISTORY.txt
git commit -m "docs: record git push history"
git push
```

## 6. Check from a clean clone

```powershell
cd $env:TEMP
git clone https://github.com/<your-user>/ur5e-iodd-pick-place.git test-clone
cd test-clone
docker compose up --build
```
