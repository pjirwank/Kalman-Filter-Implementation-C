# Kalman Filter for Constant-Acceleration Motion

A C++ simulation that estimates an object's position and velocity along one axis from noisy measurements.

## State-space model

Let $x_k = [p_k,\ v_k]^\top$, where $p_k$ is position and $v_k$ is velocity at step $k$. With acceleration $a_k$ and time step $\Delta t$, the discrete-time dynamics are

$$
x_{k+1} = A x_k + B a_k,\qquad
A = \begin{bmatrix}1 & \Delta t \\ 0 & 1\end{bmatrix},\qquad
B = \begin{bmatrix}\Delta t^2/2 \\ \Delta t\end{bmatrix}.
$$

The simulation uses $\Delta t = 0.01$ s, constant acceleration $a_k = 2$, and zero process noise ($Q = 0$).

## Measurement model

The sensor measures both position and velocity, so its measurement matrix is $I_2$. Each measurement includes a known bias $b$ and an independent draw of zero-mean Gaussian noise $\eta_k$.

$$
z_k = x_k + b + \eta_k,\qquad
b = \begin{bmatrix}0.2 \\ 0.5\end{bmatrix},\qquad
\eta_k \sim \mathcal{N}(0,R),\qquad
R = \begin{bmatrix}1.5 & 0.2 \\ 0.2 & 0.8\end{bmatrix}.
$$

Noise draws are independent across time steps. The generator uses random seed 42.

## Run

You need a C++17 compiler, Make, and Eigen. Plotting also requires Python 3 and Matplotlib.

From the project root, run:

| Command | Output |
| --- | --- |
| `make` | Compiles the simulation into `build/kalman_filter`. |
| `make run` | Builds and runs the simulation, writing `results/kalman_results.csv`. |
| `make plot` | Runs the simulation and writes the trajectory and uncertainty plots to `results/`. |

The Makefile defaults to Eigen's Homebrew include path on Apple Silicon. If Eigen is installed elsewhere, use `make plot EIGEN_INCLUDE=/path/to/eigen3`.
