# Quick Start Guide

## Installation (30 seconds)

```bash
# Navigate to project folder
cd robotics_fundamentals_projects

# Install dependencies
pip install -r requirements.txt
```

## Run All Projects (5 minutes total)

### Option 1: Run All at Once

```bash
# Run all three projects sequentially
python project1_robot_arm_kinematics/robot_arm_sim.py
python project2_mobile_robot_navigation/mobile_robot_sim.py
python project3_multi_robot_coordination/multi_robot_sim.py
```

### Option 2: Run Individually

**Project 1: Robot Arm** (~1 minute)
```bash
cd project1_robot_arm_kinematics
python robot_arm_sim.py
cd ..
```
✓ Generates 12+ plots showing kinematics and workspace

**Project 2: Mobile Navigation** (~2 minutes)
```bash
cd project2_mobile_robot_navigation
python mobile_robot_sim.py
cd ..
```
✓ Generates 7+ plots showing path planning and navigation

**Project 3: Multi-Robot** (~2 minutes)
```bash
cd project3_multi_robot_coordination
python multi_robot_sim.py
cd ..
```
✓ Generates 15+ plots showing formations and swarm behavior

## What You'll See

### Console Output
Each project prints detailed progress:
- Demo descriptions
- Performance metrics
- Algorithm parameters
- Success/failure indicators
- File generation confirmations

### Generated Files
All PNG images saved in respective project folders:
- High-resolution (150 DPI)
- Publication-quality plots
- Clear legends and labels

## Expected Runtime

- **Project 1**: ~60 seconds (workspace computation is intensive)
- **Project 2**: ~90 seconds (multiple path planning scenarios)
- **Project 3**: ~120 seconds (multiple formations + swarm simulation)
- **Total**: ~5 minutes

## Troubleshooting

### Missing Dependencies
```bash
# If matplotlib or numpy missing:
pip install numpy matplotlib

# Or use conda:
conda install numpy matplotlib
```

### Permission Errors
```bash
# Make sure you're in the right directory
ls  # Should see: project1_robot_arm_kinematics, etc.

# Check write permissions
touch test.txt && rm test.txt
```

### Display Issues (Headless Systems)
```python
# If running on server without display, add to scripts:
import matplotlib
matplotlib.use('Agg')  # Before importing pyplot
```

## Viewing Results

All generated PNG files can be viewed with any image viewer:
```bash
# Linux
eog project1_robot_arm_kinematics/*.png

# macOS
open project1_robot_arm_kinematics/*.png

# Windows
start project1_robot_arm_kinematics/*.png
```

## Next Steps

1. **Examine the code**: Each file is well-commented
2. **Modify parameters**: Try different robot configurations
3. **Add features**: Extend with your own algorithms
4. **Learn concepts**: Read the detailed READMEs in each project

## Key Files

```
robotics_fundamentals_projects/
├── README.md                          # Main documentation
├── QUICKSTART.md                      # This file
├── requirements.txt                   # Dependencies
│
├── project1_robot_arm_kinematics/
│   ├── README.md                      # Project 1 details
│   └── robot_arm_sim.py              # Main simulator
│
├── project2_mobile_robot_navigation/
│   ├── README.md                      # Project 2 details
│   └── mobile_robot_sim.py           # Main simulator
│
└── project3_multi_robot_coordination/
    ├── README.md                      # Project 3 details
    └── multi_robot_sim.py            # Main simulator
```

## Tips for Learning

1. **Start with Project 1**: Simplest concepts (single robot)
2. **Read code top-to-bottom**: Logical flow from classes to demos
3. **Visualize first**: Look at generated plots to understand behavior
4. **Experiment**: Change parameters and observe effects
5. **Read READMEs**: Detailed explanations of algorithms

## Common Modifications

### Change Robot Parameters (Project 1)
```python
# In robot_arm_sim.py
arm = RobotArm3DOF(
    link1_length=1.5,  # Changed from 1.0
    link2_length=1.0,  # Changed from 0.8
    link3_length=0.8   # Changed from 0.6
)
```

### Modify Environment (Project 2)
```python
# In mobile_robot_sim.py
grid_map.add_rectangle_obstacle(x, y, width, height)
grid_map.add_circle_obstacle(x, y, radius)
```

### Adjust Formation (Project 3)
```python
# In multi_robot_sim.py
controller = FormationController(
    formation_type='wedge',  # or 'line', 'column', 'circle', 'grid'
    spacing=1.5              # Changed from 1.2
)
```

## Performance Expectations

**Typical Output:**
- Project 1: 12 PNG files (~2 MB total)
- Project 2: 7 PNG files (~1.5 MB total)
- Project 3: 15 PNG files (~3 MB total)

**Console Output:** ~200 lines of progress information

**Success Indicators:**
- ✓ checkmarks for completed demos
- "ALL DEMOS COMPLETE!" at end
- List of generated files
- No error messages

## For PhD Applications

These projects demonstrate:
- Understanding of fundamental robotics
- Algorithm implementation skills
- Simulation and visualization ability
- Clear documentation practices
- Modular, reusable code design

**Suggestion:** Create a portfolio document combining:
- Selected plots from all three projects
- Brief explanations of algorithms
- Your modifications/extensions
- Lessons learned

---

**Questions or Issues?**
Check individual project READMEs for detailed documentation.
