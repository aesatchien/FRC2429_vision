# Running an ML detector on the Orange Pi's NPU: step by step

Written 2026-11-14. **Nothing in this file has been run on our hardware yet.** Every command
comes from Rockchip, Ultralytics or PhotonVision documentation read that day (links at the
end), or from how this repo is set up. Each step says how to check it worked. When a step
turns out wrong, fix it here and write the date next to the fix.

Why we want this, which models, and how to judge one: see
`FRC/2026/comp_system_core/docs/ORANGE_PI_ML_MODELS.md` in the robot repo. This file is only
the "how do I get it installed and running" part.

---

## For the assistant guiding someone through this

If you are an AI model helping with this, follow these rules. They matter more than speed.

1. **One step at a time.** Give the command for one step, ask for the output, compare it
   with "You should see" before going on. Do not paste three phases at once.
2. **Never skip a checkpoint.** Each phase ends with one. If it fails, stop and use the
   "If it goes wrong" table for that phase. Do not continue to the next phase hoping it
   resolves itself.
3. **Do not invent commands.** If the output does not match and this file does not cover it,
   say so, and look up the upstream page linked in that step. Package names, paths and
   versions on this platform change between releases; guesses cost hours.
4. **Record what happened.** After each phase, have the person fill in the table in
   section "Record of what we installed". Version mismatch is the most common failure here,
   and nobody remembers version numbers a week later.
5. **Know which computer a command is for.** Every command block is labelled **[PI]**
   (the Orange Pi, over SSH) or **[PC]** (the Linux side of the Windows PC, inside WSL).
   Running a [PC] command on the Pi is the classic mistake: the conversion toolkit does not
   exist for the Pi.
6. **Do not touch the running vision service more than a step says.** The robot depends on
   it. `stopcams` before a step that needs the camera, `startcams` after.
7. **Items marked UNVERIFIED** are the author's best knowledge, not confirmed against a
   current upstream page. Check them first when something fails.

---

## The whole picture

```
 [PC] Windows PC, inside WSL (Ubuntu)          [PI] Orange Pi 5 (RK3588 / RK3588S)
 ------------------------------------          -----------------------------------
 a trained model  best.pt  / yolov8n.pt
      | export with Rockchip's fork
      v
   model.onnx
      | rknn-toolkit2 convert.py
      | (quantize to INT8 with sample images)
      v
   model.rknn   ---------- scp ---------->      ~/models/model.rknn
                                                    |
                                                rknn-toolkit-lite2  (Python, in the venv)
                                                librknnrt.so        (/usr/lib, the runtime)
                                                NPU kernel driver   (comes with the OS image)
                                                    |
                                                tests/rknn_smoke.py  -> boxes
```

Three things must agree in version: the **toolkit** that made the `.rknn` on the PC, the
**runtime** `librknnrt.so` on the Pi, and `rknn-toolkit-lite2` on the Pi. This guide uses
**2.5.0** for all three, the current release on 2026-11-14. If a newer one is out, use the
same newer number everywhere; do not mix.

Words used below:

| Word | Meaning |
|---|---|
| NPU | the neural-network chip inside the RK3588. Three cores. |
| RKNN | Rockchip's model format (`.rknn`) and the software around it |
| rknn-toolkit2 | the **converter**. x86 Linux only. Lives on the PC. |
| rknn-toolkit-lite2 | the small **runner** for Python. ARM only. Lives on the Pi. |
| librknnrt.so | the runtime library the runner calls. Lives on the Pi in `/usr/lib`. |
| ONNX | a neutral model format, the stepping stone between PyTorch and RKNN |
| INT8 / quantized | weights squeezed to 8-bit integers. Needed for speed on the NPU. |
| model zoo | `airockchip/rknn_model_zoo`: Rockchip's examples and conversion scripts |

Phases, in order. Phases 1 to 4 need no training data and no game pieces:

| Phase | Where | What | Roughly |
|---|---|---|---|
| 1 | PI | check the board: OS, Python, NPU driver | 10 min |
| 2 | PI | install the runtime and the Python runner | 15 min |
| 3 | PC | set up WSL and convert the stock YOLOv8n model | 45 min |
| 4 | PI | run the stock model on the NPU, see boxes | 15 min |
| 5 | PC | convert a model we trained | 30 min + training |
| 6 | PI | use it in the vision pipeline | not written yet |

---

## Phase 1 [PI]: check the board

Connect to the Pi (replace the address with this board's; they are `10.24.29.x`):

```bash
ssh <user>@10.24.29.12
```

**1.1 Operating system and chip**

```bash
cat /etc/os-release | head -3 ; uname -m ; uname -r ; cat /proc/device-tree/compatible | tr '\0' ' ' ; echo
```

You should see: Ubuntu 22.04 or 24.04 (or Debian/Armbian), `aarch64`, a kernel version, and
a line containing `rk3588` or `rk3588s`.

**1.2 Python inside the vision venv**

```bash
source ~/robo2025/bin/activate
python --version
python -c "import numpy, cv2; print('numpy', numpy.__version__, 'opencv', cv2.__version__)"
```

You should see: Python **3.11 or 3.12**. `rknn-toolkit-lite2` 2.5.0 has wheels for Python
3.7 to 3.12 only. On 3.13 or newer there is no wheel: stop and see the table below.

**1.3 The NPU kernel driver**

```bash
sudo cat /sys/kernel/debug/rknpu/version
```

You should see one line like `RKNPU driver: v0.9.8`. Write the number down.

**Checkpoint 1:** aarch64 + rk3588, Python 3.11 or 3.12 in the venv, and a driver version
printed.

| If it goes wrong | What it means | What to do |
|---|---|---|
| `No such file or directory` for `/sys/kernel/debug/rknpu/version` | this OS image's kernel has no NPU driver (some Armbian "mainline" images) | try `sudo dmesg \| grep -i rknpu`. If that is empty too, the image cannot use the NPU: reflash with the vendor Orange Pi Ubuntu/Debian image (kernel 5.10 or 6.1 "rockchip/vendor"), then re-run `setup_files/setup.sh`. Do not try to build a kernel driver. |
| driver older than `0.9.2` | old image | it may still work; go on, but if phase 4 fails at `init_runtime`, update the OS image. (The 0.9.2 minimum is from a community guide: UNVERIFIED.) |
| Python 3.13+ in the venv | no runner wheel for it | make a second venv on Python 3.12 just for ML (`pyenv install 3.12` is what `setup_files/setup.sh` already uses for old systems), and tell the person this needs a decision before continuing |
| `~/robo2025` does not exist | board was not set up with this repo | run `bash setup_files/setup.sh` first (see `setup_files/README.txt`) |

---

## Phase 2 [PI]: install the runtime and the runner

**2.1 The runtime library**

Look at what is there first:

```bash
ls -l /usr/lib/librknnrt.so ; strings /usr/lib/librknnrt.so 2>/dev/null | grep -i "librknnrt version"
```

You should see either "No such file" or a line with a version, such as
`librknnrt version: 1.6.0 (...)`. If it already says **2.5.0**, skip to 2.2.

Otherwise install 2.5.0 (this keeps a copy of the old one):

```bash
cd ~
wget -O librknnrt.so https://github.com/airockchip/rknn-toolkit2/raw/master/rknpu2/runtime/Linux/librknn_api/aarch64/librknnrt.so
ls -l librknnrt.so
strings librknnrt.so | grep -i "librknnrt version"
```

You should see a file of several megabytes (not a few kilobytes: that would be an HTML error
page) and a version line. `master` is whatever is newest; if the line does not say 2.5.0,
note the number: that is the version the PC must use in phase 3.

```bash
[ -f /usr/lib/librknnrt.so ] && sudo cp /usr/lib/librknnrt.so /usr/lib/librknnrt.so.bak
sudo cp ~/librknnrt.so /usr/lib/librknnrt.so
sudo ldconfig
```

**2.2 The Python runner, into the vision venv**

```bash
source ~/robo2025/bin/activate
pip install rknn-toolkit-lite2==2.5.0
python -c "from rknnlite.api import RKNNLite; print('rknnlite ok')"
```

You should see `rknnlite ok`.

Then check it did not disturb the packages the vision code needs:

```bash
python -c "import numpy, cv2, ntcore, cscore; print('numpy', numpy.__version__, 'vision imports ok')"
```

**Checkpoint 2:** `rknnlite ok`, `vision imports ok`, and `librknnrt version` shows the same
major.minor as the runner (2.5).

| If it goes wrong | What it means | What to do |
|---|---|---|
| `No matching distribution found for rknn-toolkit-lite2` | wrong Python version (see 1.2) or not aarch64 | check `python --version` inside the venv |
| pip wants to downgrade/upgrade `numpy` or `opencv` | the runner pins a numpy range | stop. Run `pip install rknn-toolkit-lite2==2.5.0 --dry-run` to see what would change, and decide with the person. Whether 2.5.0 works with numpy 2.x is UNVERIFIED. If it must change numpy, use a separate venv for ML rather than breaking the tag pipeline. |
| `ImportError: ... librknnrt.so: cannot open shared object file` | library not in `/usr/lib` | redo 2.1; check `ls -l /usr/lib/librknnrt.so` |
| the downloaded `librknnrt.so` is tiny | GitHub returned a web page | open the URL in a browser, download the file there, and copy it over with `scp` |

After this phase, **restart the vision service and confirm it still runs** (`restartcams`,
then `logcams`). Installing a package into its venv is the one thing here that can break
the robot's cameras.

---

## Phase 3 [PC]: set up the converter and convert the stock model

The converter needs x86 Linux. On the Windows PC that means WSL.

**3.1 Install WSL (once).** Check first, in Windows PowerShell: `wsl -l -v`. If it lists an
Ubuntu at version 2, WSL is already there: open it (`wsl -d Ubuntu-22.04`) and go to 3.2.
(The team laptop checked on 2026-11-14 already has `Ubuntu` and `Ubuntu-22.04`, both
WSL 2.) Otherwise, as administrator:

```powershell
wsl --install -d Ubuntu-24.04
```

Reboot if asked, open "Ubuntu" from the Start menu, make a username and password. Everything
else in this phase is typed in that Ubuntu window.

**3.2 Tools and a Python environment for conversion**

```bash
sudo apt-get update && sudo apt-get install -y python3-venv python3-pip git wget libgl1 libglib2.0-0
python3 --version
python3 -m venv ~/rknn-env
source ~/rknn-env/bin/activate
pip install --upgrade pip
```

You should see Python 3.12 (Ubuntu 24.04) or 3.10 (22.04). The converter supports 3.6 to
3.12.

**3.3 Install the converter**

```bash
pip install rknn-toolkit2==2.5.0
python -c "from rknn.api import RKNN; print('rknn-toolkit2 ok')"
```

This downloads a lot (it brings PyTorch and ONNX with it); allow several minutes.

If the runtime on the Pi was not 2.5.0 (step 2.1), install that version here instead.

**3.4 Get Rockchip's examples**

```bash
cd ~
git clone --depth 1 https://github.com/airockchip/rknn_model_zoo.git
cd rknn_model_zoo/examples/yolov8/model
bash ./download_model.sh
ls -l
```

You should see `yolov8n.onnx`, roughly 12 MB. This is not the ordinary Ultralytics export:
Rockchip cut off the last layers so the NPU can run it (see `vision/rknn_decode.py` for what
that means).

**3.5 Convert it**

```bash
cd ~/rknn_model_zoo/examples/yolov8/python
python convert.py ../model/yolov8n.onnx rk3588 i8 ../model/yolov8n.rknn
ls -l ../model/yolov8n.rknn
```

Arguments: the ONNX file, the chip (`rk3588` is right for both the 5 Pro's RK3588S and the 5
Max's RK3588), `i8` for 8-bit quantization, and where to write the result. It prints a lot,
ends with `done`, and leaves a `.rknn` file of a few megabytes.

**3.6 Copy the model and a test picture to the Pi**

```bash
ssh <user>@10.24.29.12 "mkdir -p ~/models"
scp ../model/yolov8n.rknn ../model/bus.jpg <user>@10.24.29.12:~/models/
```

**Checkpoint 3:** `~/models/yolov8n.rknn` and `~/models/bus.jpg` exist on the Pi
(`ssh <user>@10.24.29.12 "ls -l ~/models"`).

| If it goes wrong | What it means | What to do |
|---|---|---|
| `No matching distribution found for rknn-toolkit2` | PyPI has no wheel for this Python, or you are not on x86 Linux (e.g. typed it on the Pi, or in Windows Python) | check `uname -m` says `x86_64` and `python --version` is 3.8 to 3.12. Fallback: the wheels are in the repo, `git clone --depth 1 https://github.com/airockchip/rknn-toolkit2` then `pip install rknn-toolkit2/rknn-toolkit2/packages/x86_64/rknn_toolkit2-*-cp312-*.whl` (pick the `cp3xx` matching your Python). That PyPI carries the x86 wheel is UNVERIFIED; the repo path is the documented one. |
| `download_model.sh` fails or the file is tiny | Rockchip's file host is unreachable | the README in that folder lists a direct link; or download from a browser and copy into the `model` folder |
| `convert.py` cannot find the calibration images | the script reads a list of sample images at `../../../datasets/COCO/coco_subset_20.txt` | check that file exists in the clone; if the repo layout changed, open `convert.py`, find `DATASET_PATH` near the top, and point it at any text file listing 20+ image paths |
| `libGL.so.1: cannot open shared object file` | OpenCV needs a system library | `sudo apt-get install -y libgl1 libglib2.0-0` |
| WSL cannot reach `10.24.29.x` | WSL networking does not see the robot network | copy the two files to Windows instead (`cp ../model/yolov8n.rknn ../model/bus.jpg /mnt/c/Users/<you>/Downloads/`) and `scp` them from PowerShell |

---

## Phase 4 [PI]: run it on the NPU

The repo has a script for this, `tests/rknn_smoke.py`. It stops with a plain message at the
first thing that fails.

```bash
gopy                       # cd to the 2026 folder of this repo
git pull
source ~/robo2025/bin/activate
python tests/rknn_smoke.py --model ~/models/yolov8n.rknn
```

You should see, in order:

1. `importing rknnlite ... ok`
2. `loading ...` then lines from the runtime itself that include **`librknnrt version: 2.5.0`**
   and **`driver version: 0.9.x`**. Write both down.
3. nine `output` lines, with these shapes:
   `(1, 64, 80, 80)`, `(1, 80, 80, 80)`, `(1, 1, 80, 80)`, then the same three at `40, 40`
   and at `20, 20`.
4. a speed line, e.g. `13.0 ms each = 77 FPS (INFERENCE ONLY, core(s) 0, 640x640)`. Rockchip
   quotes about 76 FPS for this model on one core; anything from 40 to 90 is plausible.

Now a real picture:

```bash
python tests/rknn_smoke.py --model ~/models/yolov8n.rknn --image ~/models/bus.jpg
```

You should see about five detections: four `class 0` (person) and one `class 5` (bus), with
scores from about 0.3 to 0.9. Rockchip's own result for this picture is:

```
person @ (211 241 283 507) 0.873
person @ (109 235 225 536) 0.866
person @ (476 222 560 521) 0.863
bus @ (99 136 550 456) 0.859
person @ (80 326 116 513) 0.311
```

Ours should agree to within a few pixels and a few hundredths. The picture with boxes is
saved as `rknn_smoke_out.jpg`; copy it to the PC to look at it
(`scp <user>@10.24.29.12:~/git/FRC2429_vision/2026/rknn_smoke_out.jpg .`).

Optional, with a robot camera (stop the vision service first, start it after):

```bash
stopcams
python tests/rknn_smoke.py --model ~/models/yolov8n.rknn --camera 0
startcams
```

Hold a ball in view: the stock model knows COCO's `sports ball`, **class 32**. If it finds
FUEL at all, that is a free preview of what a trained model will do.

All three NPU cores, for comparison: add `--cores all`.

**Checkpoint 4:** nine outputs with the shapes above, a speed line, and the bus picture
gives a bus and people. **This is the milestone: the NPU works and our decoding is right.**
Replace "nothing has been run on our hardware" at the top of this file with the date and the
numbers.

| If it goes wrong | What it means | What to do |
|---|---|---|
| `init_runtime failed` | runtime missing/mismatched, wrong chip in the model, or no NPU driver | re-check 1.3 and 2.1; confirm the model was converted with `rk3588`; compare the versions the runtime prints with the PC's toolkit version |
| a warning that the model and runtime versions differ, but it runs | toolkit on the PC is newer or older than `librknnrt.so` | make them the same (reinstall one side), then re-convert. Mismatches are also a known cause of slow inference. |
| the outputs are not 9 arrays, or shapes differ (e.g. one array `(1, 84, 8400)`) | the model is an ordinary Ultralytics export, not Rockchip's cut-off version | re-do 3.4: the ONNX must come from the model zoo download or from Rockchip's export fork (phase 5) |
| boxes are in the wrong place or there are hundreds | `vision/rknn_decode.py` does not match this model's layout | this file's math is tested only on made-up data. Compare with `rknn_model_zoo/examples/yolov8/python/yolov8.py` (`post_process`, `box_process`, `dfl`) and fix ours. |
| speed is under 20 FPS | NPU not at full clock, or version mismatch | `sudo cat /sys/kernel/debug/rknpu/load` while it runs should show a core busy; check the versions agree |
| `--camera 0` cannot read | the vision service owns the camera | `stopcams` first |

---

## Phase 5 [PC]: convert a model we trained

Training itself (collecting pictures, labelling, how many, how to split) is in
`ORANGE_PI_ML_MODELS.md` section 7 and is not repeated here. This phase starts from a
trained **YOLOv8n** weights file, `best.pt`, and a folder of a few hundred of **our own**
camera frames for calibration.

There are three ways to get from `best.pt` to `.rknn`. Use route A.

### Route A (recommended): Rockchip's export fork + the model zoo

This is the same path as phases 3 and 4, so `rknn_smoke.py` and `vision/rknn_decode.py`
work on the result unchanged.

**5.1 Get Rockchip's fork of Ultralytics** (it is what writes the cut-off ONNX):

```bash
source ~/rknn-env/bin/activate
cd ~
git clone --depth 1 https://github.com/airockchip/ultralytics_yolov8.git
cd ultralytics_yolov8
```

**5.2 Tell it which model.** Open `ultralytics/cfg/default.yaml`, find the line starting
`model:` and set it to the full path of our weights:

```
model: /home/<you>/models/best.pt
```

**5.3 Export to ONNX**

```bash
export PYTHONPATH=./
python ./ultralytics/engine/exporter.py
```

You should see it finish with an `.onnx` path; the file appears next to `best.pt`
(`best.onnx`).

**5.4 Use our pictures for calibration.** Quantizing with generic photos costs accuracy on
a model that looks at an FRC field. Make a list of 100 to 300 of our frames, covering near,
far, bright, dim, and empty floor:

```bash
ls /home/<you>/calib/*.jpg | head -300 > /home/<you>/calib/list.txt
wc -l /home/<you>/calib/list.txt
```

Then open `~/rknn_model_zoo/examples/yolov8/python/convert.py`, find `DATASET_PATH` near the
top and set it to `/home/<you>/calib/list.txt`.

**5.5 Convert, copy, test**

```bash
cd ~/rknn_model_zoo/examples/yolov8/python
python convert.py /home/<you>/models/best.onnx rk3588 i8 /home/<you>/models/fuel.rknn
scp /home/<you>/models/fuel.rknn <user>@10.24.29.12:~/models/
```

On the Pi:

```bash
python tests/rknn_smoke.py --model ~/models/fuel.rknn --camera 0
```

You should see nine outputs again, but the class arrays now have our class count, e.g.
`(1, 1, 80, 80)` for a one-class model, and detections are `class 0`.

| If it goes wrong | What it means | What to do |
|---|---|---|
| the fork cannot load `best.pt` (errors about missing modules or attributes while unpickling) | `best.pt` was trained with a much newer Ultralytics than this fork is based on | KNOWN RISK, UNVERIFIED how often it bites. Either train with the fork itself (`pip install -e .` inside `ultralytics_yolov8`, then train as usual), or use route B. For YOLO11 weights Rockchip has a separate fork, `airockchip/ultralytics_yolo11`, and the model zoo example folder is `examples/yolo11`. |
| accuracy on the Pi is clearly worse than on the PC | quantization | check the calibration list really is our images; compare `.pt` and `.rknn` on the same test pictures (the acceptance table in `ORANGE_PI_ML_MODELS.md` section 7). To see whether quantization is the cause, convert once with `fp` instead of `i8`: slower, but not quantized. |

### Route B: PhotonVision's notebook

PhotonVision publishes a Google Colab notebook that does 5.1 to 5.5 in the cloud:
`scripts/rknn_conversion.ipynb` in the PhotonVision repository. In Colab choose
File > Open notebook > GitHub, paste `https://github.com/PhotonVision/photonvision`, pick
the notebook, and follow its cells. It wants a PyTorch YOLOv5, v8 or v11 model and produces
a quantized 640x640 `.rknn`.

Use this if route A's fork will not load the weights, or if nobody wants to maintain WSL.
The result should have the same nine-output layout (PhotonVision uses the same Rockchip
head); confirm with `rknn_smoke.py` rather than assuming. UNVERIFIED.

A model made this way can also be uploaded straight into PhotonVision on an Orange Pi,
which keeps PhotonVision available as a fallback to our own pipeline.

### Route C: Ultralytics' own RKNN export

```python
from ultralytics import YOLO
YOLO("best.pt").export(format="rknn", name="rk3588", quantize=8, data="ours.yaml")
```

One line on the PC, and on the Pi `pip install ultralytics` then
`YOLO("./best_rknn_model")("picture.jpg")`. Simplest, but **not recommended for us**:

- the result is a folder that only the Ultralytics runtime understands; `rknn_smoke.py` and
  `vision/rknn_decode.py` do not apply, and PhotonVision cannot use it;
- it puts all of Ultralytics and PyTorch into the vision venv on the robot;
- Ultralytics says its INT8 accuracy has so far been validated only in the simulator, not
  on Rockchip hardware.

Fine for a quick experiment on a bench board. Not for the robot.

---

## Phase 6 [PI]: use it in the vision pipeline (not written yet)

This is code to write, not an install step. The plan, so the next person does not start
from zero:

1. A detector class beside `vision/detect_hsv.py`, e.g. `vision/detect_ml.py`, that owns one
   `RKNNLite` object and returns the **same dictionary** `HSVDetector.process()` returns:
   `targets`, `ids`, `distances`, `rotations`, `strafes`, `heights`, `cx`, `cy`. Then
   `vision/network.py` and `vision/field_targets.py` publish it with no changes, including
   the `field_positions` list the robot's `DriveThroughTargets` uses.
2. Inside it: `letterbox()` the frame, BGR to RGB, `rknn.inference()`, `decode()` from
   `vision/rknn_decode.py`, map each box back to camera pixels, then distance and rotation
   from the box exactly as `detect_hsv.py` does from a contour's bounding box.
3. A label for it in `config/vision.json` (e.g. `"colors": ["fuel"]`) so its topics are
   `/Cameras/<Camera>/fuel/...`, next to `yellow`, and HSV and ML can be compared live.
4. One NPU core per camera (`core_mask=RKNNLite.NPU_CORE_0`, `_1`, `_2`). Each camera is its
   own process in `main_multi_processor.py`, so each loads its own copy of the model.
5. Measure before trusting: end-to-end FPS with the real camera, and whether the tag thread
   slows down. Tag detection is CPU work and should not fight the NPU, but that is
   UNVERIFIED.

---

## Record of what we installed

Fill this in as you go. One column per board.

| | Board 1 | Board 2 |
|---|---|---|
| Hostname / IP | | |
| Board (5 Pro / 5 Max / 5 / 5B) | | |
| OS image and version (1.1) | | |
| Kernel `uname -r` (1.1) | | |
| Python in venv (1.2) | | |
| NPU driver version (1.3) | | |
| `librknnrt.so` version (2.1) | | |
| `rknn-toolkit-lite2` version (2.2) | | |
| numpy / opencv after install (2.2) | | |
| PC: `rknn-toolkit2` version (3.3) | | |
| Stock yolov8n: FPS one core / all cores (4) | | |
| Bus picture matched Rockchip's result? (4) | | |
| Date, and who did it | | |

---

## What in this file is not verified

- No command here has been run on our boards.
- That `pip install rknn-toolkit2` finds an x86 wheel on PyPI (the repo's `packages/` folder
  is the documented source; PyPI is believed to mirror it).
- That `rknn-toolkit-lite2` 2.5.0 is happy with the numpy the vision venv already has.
- The exact wording of the lines the runtime prints, and the exact output file name the
  export fork writes.
- That weights trained with current Ultralytics load in Rockchip's export fork.
- That PhotonVision's notebook output has the same nine-output layout.
- `vision/rknn_decode.py` against a real model (its unit tests use made-up tensors).
- The minimum NPU driver version.

## Sources (read 2026-11-14)

- Rockchip conversion toolkit, runner wheels and runtime library: https://github.com/airockchip/rknn-toolkit2
- `rknn-toolkit-lite2` on PyPI (2.5.0, Python 3.7 to 3.12, aarch64 only): https://pypi.org/project/rknn-toolkit-lite2/
- Model zoo, YOLOv8 example (download, `convert.py`, expected bus result, output layout): https://github.com/airockchip/rknn_model_zoo/blob/main/examples/yolov8/README.md
- Rockchip's Ultralytics export fork: https://github.com/airockchip/ultralytics_yolov8/blob/main/RKOPT_README.md
- Ultralytics RKNN export guide (route C; x86-only export; `librknnrt.so` location): https://docs.ultralytics.com/integrations/rockchip-rknn/
- PhotonVision on Orange Pi 5 (route B; model requirements): https://docs.photonvision.org/en/latest/docs/objectDetection/opi.html
- Checking the driver version, community guides (Radxa docs and others): https://docs.radxa.com/en/rock5/rock5b/low-level-dev/rknn-toolkit2
