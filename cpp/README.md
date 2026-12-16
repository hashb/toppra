# Description
This is a C++ implementation of the TOPP-RA algorithm.

# Building

```sh
# clone
git clone -b develop https://github.com/hungpham2511/toppra

# build
mkdir -p cpp/build && cd cpp/build
cmake ..
make -j4

# run test
./tests/all_tests
```

## Running test with pinocchio
`pinocchio` is used in toppra to calculate kinematical quantities such
as end-effector pose jacobians, required for task-space velocity
consraint. 

Install `pinocchio` bindings (see below) and example from robotpkg,
then setup environment variables before building

``` sh
# Building
export LD_LIBRARY_PATH=/opt/openrobots/lib:${LD_LIBRARY_PATH}
export CMAKE_PREFIX_PATH=/opt/openrobots
```

Add `-DBUILD_WITH_PINOCCHIO=ON` to the cmake command.

To run the tests

``` sh
# Running
export ROS_PACKAGE_PATH=/opt/openrobots/share
export PYTHONPATH=/opt/openrobots/lib/python3.6/site-packages:$PYTHONPATH
# or any python version that you install
```

## How to install optional dependencies:

- GLPK: `sudo apt install libglpk-dev`
- qpOASES: `sudo apt install robotpkg-qpoases` (follow http://robotpkg.openrobots.org/debian.html for robotpkg)
- pinocchio: `sudo apt install robotpkg-pinocchio` (follow http://robotpkg.openrobots.org/debian.html for robotpkg)


## Building Python bindings

From the repository root, use the same Python environment for CMake and
the editable Python package. Install Eigen 3.4 or later first.

```sh
python -m pip install pybind11 -e ./python
cmake -S cpp -B cpp/build -DCMAKE_BUILD_TYPE=Release -DPYTHON_BINDINGS=ON \
  -DPython_EXECUTABLE="$(python -c 'import sys; print(sys.executable)')" \
  -Dpybind11_DIR="$(python -m pybind11 --cmakedir)"
cmake --build cpp/build -j4
python -c "from toppra.cpp import toppra_int"
```

CMake places the extension in `python/toppra/cpp`. Both C++ trajectory
constructors take **squared path speeds** directly from
`data.parametrization`. The pure Python constructors take path speeds.

```python
import toppra.cpp as cpp

bc = cpp.BoundaryCond("natural")
path = cpp.PiecewisePolyPath.CubicSpline([[0, 0], [1, 1], [2, 0]], [0, 0.5, 1], [bc, bc])
velocity = cpp.LinearJointVelocity([-1, -1], [1, 1])
acceleration = cpp.LinearJointAcceleration([-2, -2], [2, 2])
solver = cpp.TOPPRA([velocity, acceleration], path)
solver.setGridpoints(path.proposeGridpoints(maxErrThreshold=1e-3))
if solver.computePathParametrization() != cpp.ReturnCode.OK:
    raise RuntimeError("Path parametrization failed")

data = solver.parametrizationData
trajectory = cpp.ParametrizeSpline(path, data.gridpoints, data.parametrization)
if not trajectory.validate():
    raise RuntimeError("Invalid trajectory")
positions = trajectory(trajectory.getTimes())
midpoint_velocity = trajectory(trajectory.duration / 2, 1)
```

Use `cpp.ParametrizeConstAccel` for constant path acceleration per interval.
Both outputs support scalar and vector times and derivative orders 0, 1 and 2.

## Issues during build

``` sh
/usr/local/include/pybind11/detail/common.h:112:10: fatal error: Python.h: No such file or directory
 #include <Python.h>
          ^~~~~~~~~~
compilation terminated.
```
This is because during compilation, `pybind11` can not find the Python header files. 
Check that you have `libpython-dev` or `libpython3-dev` installed and whether the 
correct Python executable  is found during cmake step. You should see something similar to
below:

``` sh
-- Found PythonInterp: /usr/bin/python3.7 (found suitable version "3.7.4", minimum required is "3.7")
-- Found PythonLibs: /usr/lib/x86_64-linux-gnu/libpython3.7m.so
-- Found /usr/include/python3.7m /usr/bin/python3.7
```

If this error persists, try give more hint to CMake `FindPython`
module by adding these flags to the cmake command:
``` sh
-DPYTHON_BINDINGS=ON -DPYBIND11_PYTHON_VERSION=3.7 -DPython_EXECUTABLE=/usr/bin/python3.7 
```

## Building doxygen doc

Make sure that `doxygen` is installed and available. Running cmake
normally will create a rule for building doc with doxygen.

``` sh
# Run cmake normally
make doc
# The documentation is available at doc/doc/html/index.html
```

# Using TOPPRA in CMake-based project

In your CMakeLists.txt,
```cmake
# The following line defines cmake target toppra::toppra
find_package(toppra)
...
target_link_library(foo PUBLIC toppra::toppra)
```



