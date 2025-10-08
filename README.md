# Particles Filter Simulator

![Simulator sample](./imgs/p_filter_simulator-v1-full-800.gif)

## Installation Setup

### Create Virtual Environment

1. Create a virtual environment at the repository root:

    ```bash
    python -m venv venv-p-filter
    ```

2. Activate the virtual environment:

    ```bash
    source ./venv-p-filter/bin/activate
    ```

    > **Note:** To return to the host environment, simply execute: `deactivate`

3. Install required packages:

    ```bash
    pip install setuptools Cython
    ```

4. Install RangLibC (required dependency):

    ```bash
    git clone https://gitlab.inria.fr/socialnav/multisoc/range_libc.git
    cd range_libc
    ```

    ```bash
    cd pywrapper
    python -m pip install .
    ```

5. Return to the root directory:

    ```bash
    cd ../..
    ```

6. Clone the current repository:

    ```bash
    git clone https://gitlab.com/js-ros-training/particles_filter_simulator_student.git
    cd particles_filter_simulator_student
    ```

7. Install remaining requirements:

    ```bash
    pip install -r requirements.txt
    ```

## How to Start

- Start the simulation in simple mode:

    ```bash
    python simulator.py --simple
    ```

- Start the simulation in normal mode:

    ```bash
    python simulator.py
    ```

# Simple Mode

## Environment Parameter Influences

### Classic Parameters

![Classic](video/gif/classic.gif)

Standard simulation with default parameters.

### Increased Array Count and Particles

![Everything](video/gif/everythong.gif)

**Effect:** Decreases time to locate the robot and increases the probability of finding it from the start.

### Increased X Sigma Generation

![Sigma X](video/gif/sigma_X.gif)

**Effect:** Particles explore more along the X-axis, making it easier to find the target. However, if sigma is too high, precision decreases once the target is found.

### Increased Y Sigma Generation

![Sigma Y](video/gif/sigma_Y.gif)

**Effect:** Similar to X sigma. In this specific case, it's not particularly useful since movement is primarily along the X-axis.

### Increased Theta Sigma Generation

![Sigma Theta](video/gif/sigmae_theta.gif)

**Effect:** Similar to X and Y sigma, but affects robot orientation detection. This is crucial for distinguishing particles at the same location but with different orientations.

## Weight Model Influences

The first five videos use a Gaussian distribution to evaluate the weight of each array of a particle, then sum them:

```python
sigma = self.particle_config.RANGE_MEASURE_ERROR_SIGMA
for p in self.particles_list:
    weight = 1.0
    for pr, rr in zip(p.ranges, robot.ranges):
        # Gaussian likelihood
        prob = math.exp(-0.5 * ((pr - rr) ** 2) / (sigma ** 2)) / (math.sqrt(2 * math.pi) * sigma)
        weight *= prob
    p.weight = weight
```

### Logarithmic Weight Calculation

![Log](video/gif/log.gif)

Alternative approach using logarithmic equations to calculate weights:

```python
sigma = self.particle_config.RANGE_MEASURE_ERROR_SIGMA
for p in self.particles_list:
    log_weight = 0.0
    for pr, rr in zip(p.ranges, robot.ranges):
        diff = pr - rr
        log_weight += -0.5 * (diff ** 2) / (sigma ** 2)
```

## Motion Model Error Influences

### Gaussian Noise Model

The previous videos used a motion model error with Gaussian noise:

```python
# Standard deviation of noise (adjust according to your system)
sigma_v = self.config.VELOCITY_MEASURE_ERROR_SIGMA     
sigma_theta = self.config.ROTATION_MEASURE_ERROR_SIGMA 

# Adding Gaussian noise
throttle_with_error_velocity = throttle + np.random.normal(0, sigma_v)
guidon_with_error_theta = guidon + np.random.normal(0, sigma_theta)
```

### Proportional Error Model

![Error Model](video/gif/error_model.gif)

In this video, we also used proportional error:

```python
sigma_v = self.config.VELOCITY_MEASURE_ERROR_SIGMA     
sigma_theta = self.config.ROTATION_MEASURE_ERROR_SIGMA 

k_v = abs(throttle) * sigma_v + 1e-6
k_t = abs(guidon) * sigma_theta + 1e-6

throttle_with_error_velocity = throttle + np.random.normal(0, k_v)
guidon_with_error_theta = guidon + np.random.normal(0, k_t)
```

**Observation:** Even though some particles find the robot, they exhibit significant movement, and some fail to locate it.

## Observation Model Error Influences

In the weight model, we can observe a sigma parameter with `self.particle_config.RANGE_MEASURE_ERROR_SIGMA`.

This parameter generates error during measurement and directly impacts the weight calculation. Some particles will receive good weights even if they are not optimal.

![Error Sigma](video/gif/error_sigma.gif)


## Standard Mode

![Standard](video/gif/standard.gif)

**Observation:** We can see that particles will start to converge to the best particle at the beginning, which is far from optimal. However, with sufficient sigma X/Y/theta values and a bit of luck, they will eventually find the robot!