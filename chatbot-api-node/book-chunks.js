/**
 * GENERATED FILE — do not edit by hand.
 * Bundled Physical AI textbook chunks for card-free BM25 retrieval
 * (see retrieval.js). Regenerate after chapter edits:
 *   node scripts/build-chunks.js
 * Source: frontend/docs/ (14 chapter files, 500 chunks).
 */

export const BOOK_CHUNKS = [
 {
  "chapter": "Introduction",
  "week": 0,
  "title": "Introduction",
  "heading": "",
  "url": "/docs/intro",
  "text": "Welcome to **Physical AI & Humanoid Robotics**, a free 13-week textbook on robots that see, think, and act. It covers the concepts needed to understand and build humanoid robots with AI capabilities."
 },
 {
  "chapter": "Introduction",
  "week": 0,
  "title": "Introduction",
  "heading": "Course Overview",
  "url": "/docs/intro",
  "text": "This textbook is organized into six parts: 1. **Introduction to Physical AI** - Weeks 1-2 2. **ROS 2 Fundamentals** - Weeks 3-5 3. **Robot Simulation** - Weeks 6-7 (Gazebo and NVIDIA Isaac Sim) 4. **NVIDIA Isaac Platform** - Weeks 8-10 5. **Humanoid Robot Development** - Weeks 11-12 6. **Conversational Robotics and Capstone** - Week 13"
 },
 {
  "chapter": "Introduction",
  "week": 0,
  "title": "Introduction",
  "heading": "Interactive Features",
  "url": "/docs/intro",
  "text": "This textbook includes several features to help you learn: - **AI Assistant**: Ask questions about the content and get answers based on the textbook. Sign in to use it. - **Personalization**: Content adapts based on your technical background and hardware access. - **Urdu Translation**: Translate chapters to Urdu for better understanding."
 },
 {
  "chapter": "Introduction",
  "week": 0,
  "title": "Introduction",
  "heading": "Learning Objectives",
  "url": "/docs/intro",
  "text": "By the end of this course, you will be able to: - Design and implement robotic systems using ROS 2 - Create simulations using Gazebo and NVIDIA Isaac Sim - Develop AI-powered robot control systems - Integrate vision, language, and action systems for humanoid robots"
 },
 {
  "chapter": "Introduction",
  "week": 0,
  "title": "Introduction",
  "heading": "Prerequisites",
  "url": "/docs/intro",
  "text": "- Basic programming knowledge (Python preferred) - Understanding of linear algebra and calculus - Familiarity with Linux command line"
 },
 {
  "chapter": "Introduction",
  "week": 0,
  "title": "Introduction",
  "heading": "Check Your Understanding",
  "url": "/docs/intro",
  "text": "<Quiz quizId=\"course-overview\" questions={INTRO_QUIZZES['course-overview'].questions} />"
 },
 {
  "chapter": "Week 1",
  "week": 1,
  "title": "Introduction to Physical AI",
  "heading": "",
  "url": "/docs/week1/intro-physical-ai",
  "text": "This chapter introduces the fundamental concepts of Physical AI - AI systems that function in reality and comprehend physical laws. The focus is on bridging the gap between digital AI and the physical world."
 },
 {
  "chapter": "Week 1",
  "week": 1,
  "title": "Introduction to Physical AI",
  "heading": "Learning Objectives",
  "url": "/docs/week1/intro-physical-ai",
  "text": "By the end of this week, you will be able to: - Define Physical AI and embodied intelligence - Understand the transition from digital AI to physical AI systems - Identify key challenges in physical AI applications - Recognize the role of humanoid robots in human-centered environments"
 },
 {
  "chapter": "Week 1",
  "week": 1,
  "title": "Introduction to Physical AI",
  "heading": "What is Physical AI?",
  "url": "/docs/week1/intro-physical-ai",
  "text": "Physical AI represents a significant evolution in artificial intelligence, moving beyond digital environments into the physical world. Unlike traditional AI systems that operate in virtual spaces, Physical AI systems must: - **Perceive physical environments**: Understanding spatial relationships, physics, and real-world dynamics - **Comprehend physical laws**: Applying knowledge of gravity, friction, momentum, and other physical principles - **Interact with physical objects**: Manipulating real-world objects with appropriate force and precision - **Navigate complex environments**: Moving through spaces designed for humans and other physical entities"
 },
 {
  "chapter": "Week 1",
  "week": 1,
  "title": "Introduction to Physical AI",
  "heading": "The Physical AI Paradigm",
  "url": "/docs/week1/intro-physical-ai",
  "text": "Physical AI systems differ from digital AI in several key ways: | Digital AI | Physical AI | |------------|-------------| | Operates in virtual environments | Operates in real physical environments | | Processes digital data | Processes sensor data from physical world | | Outputs digital decisions | Outputs physical actions | | Minimal safety constraints | Critical safety and reliability requirements | | Low latency requirements | Real-time response requirements | | No physical consequences | Actions have real physical consequences |"
 },
 {
  "chapter": "Week 1",
  "week": 1,
  "title": "Introduction to Physical AI",
  "heading": "Embodied Intelligence",
  "url": "/docs/week1/intro-physical-ai",
  "text": "Embodied intelligence is a core principle of Physical AI, suggesting that intelligence emerges from the interaction between an agent and its physical environment. This concept is crucial for humanoid robotics: - **Sensory-motor coupling**: Intelligence arises from the continuous interaction between sensing and acting - **Environmental affordances**: The environment provides constraints and opportunities that shape intelligent behavior - **Morphological computation**: The physical form of the agent contributes to its intelligent behavior"
 },
 {
  "chapter": "Week 1",
  "week": 1,
  "title": "Introduction to Physical AI",
  "heading": "Why Humanoid Forms Matter",
  "url": "/docs/week1/intro-physical-ai",
  "text": "Humanoid robots are particularly relevant for Physical AI because: 1. **Environmental compatibility**: Designed to operate in human-centered spaces 2. **Social interaction**: Human-like form enables natural human-robot interaction 3. **Learning advantages**: Can leverage human environments and data for training 4. **Functional versatility**: Human-like dexterity and mobility for diverse tasks"
 },
 {
  "chapter": "Week 1",
  "week": 1,
  "title": "Introduction to Physical AI",
  "heading": "The Digital-to-Physical Bridge",
  "url": "/docs/week1/intro-physical-ai",
  "text": "The transition from digital AI to Physical AI involves several critical components:"
 },
 {
  "chapter": "Week 1",
  "week": 1,
  "title": "Introduction to Physical AI",
  "heading": "Sensor Systems",
  "url": "/docs/week1/intro-physical-ai",
  "text": "- **LiDAR**: Light Detection and Ranging for 3D environment mapping - **Cameras**: Visual perception for object recognition and scene understanding - **IMUs**: Inertial Measurement Units for balance and orientation - **Force/Torque sensors**: Physical interaction feedback"
 },
 {
  "chapter": "Week 1",
  "week": 1,
  "title": "Introduction to Physical AI",
  "heading": "Actuator Systems",
  "url": "/docs/week1/intro-physical-ai",
  "text": "- **Servo motors**: Precise joint control for manipulation and locomotion - **Hydraulic/pneumatic systems**: High-force actuation for heavy-duty tasks - **Tactile sensors**: Fine manipulation feedback"
 },
 {
  "chapter": "Week 1",
  "week": 1,
  "title": "Introduction to Physical AI",
  "heading": "Control Systems",
  "url": "/docs/week1/intro-physical-ai",
  "text": "- **Real-time processing**: Sub-millisecond response requirements - **Safety-critical operations**: Fail-safe mechanisms and emergency procedures - **Adaptive control**: Adjusting to changing environmental conditions"
 },
 {
  "chapter": "Week 1",
  "week": 1,
  "title": "Introduction to Physical AI",
  "heading": "Why Physical AI Is Hard",
  "url": "/docs/week1/intro-physical-ai",
  "text": "Moving AI into the physical world adds problems that digital AI never faces. Four of them come up in almost every chapter of this book: - **The world is uncertain.** A camera image is noisy, a lidar reading has gaps, and a joint encoder drifts. A physical AI system must act on incomplete information and keep working when a sensor fails or a reading is wrong. - **Actions cannot be undone.** A wrong answer from a chatbot costs nothing. A wrong step from a humanoid can damage the robot, the room, or a person nearby. Every action has to pass safety checks before it runs. - **Time is strict.** A robot that decides to catch a falling object one second too late has already failed. Perception, decision, and action must happen inside tight time limits, often in milliseconds. - **Simulation is not reality.** A policy trained in a simulator usually performs worse on the real robot — the *reality gap*. Friction, sensor noise, and wear are hard to model exactly. Closing that gap is the subject of Week 10."
 },
 {
  "chapter": "Week 1",
  "week": 1,
  "title": "Introduction to Physical AI",
  "heading": "Why Physical AI Is Hard",
  "url": "/docs/week1/intro-physical-ai",
  "text": "A policy trained in a simulator usually performs worse on the real robot — the *reality gap*. Friction, sensor noise, and wear are hard to model exactly. Closing that gap is the subject of Week 10. These four problems explain the shape of this course: ROS 2 for reliable communication between parts of the system (Weeks 3-5), simulation for safe practice (Weeks 6-7), the Isaac platform for perception and planning (Weeks 8-10), and careful control for the humanoid body (Weeks 11-12)."
 },
 {
  "chapter": "Week 1",
  "week": 1,
  "title": "Introduction to Physical AI",
  "heading": "The Sense–Think–Act Loop",
  "url": "/docs/week1/intro-physical-ai",
  "text": "Every physical AI system, from a simple line-following robot to a humanoid, runs the same loop: sense the world, decide what to do, act — then sense again. Here is that loop in its simplest form, with a simulated distance sensor: ![The Sense–Think–Act loop](/img/diagrams/sense-think-act.svg) def sense(): \"\"\"Read the distance to the nearest obstacle (metres).\"\"\" # In a real robot this reads a lidar or ultrasonic sensor. # Here we simulate it: the obstacle is 0.8 m ahead. return 0.8 def decide(distance): \"\"\"Choose an action based on the sensor reading.\"\"\" if distance < 0.5: return \"stop\" elif distance < 1.0: return \"slow down\" else: return \"move forward\" def act(action): \"\"\"Carry out the chosen action.\"\"\" print(f\"Action: {action}\") distance = sense() action = decide(distance) act(action) The robot in this example does almost nothing — but the structure is the same one you will build on all course: replace `sense()` with real cameras and lidar (Weeks 2, 8-9), replace `decide()` with a planner or a learned policy (Weeks 8-10, 13), and replace `act()` with motor commands through ROS 2 (Weeks 3-5). When the loop runs fast enough and safely enough, the robot looks intelligent."
 },
 {
  "chapter": "Week 1",
  "week": 1,
  "title": "Introduction to Physical AI",
  "heading": "Physical AI in Humanoid Robotics",
  "url": "/docs/week1/intro-physical-ai",
  "text": "Humanoid robots represent the pinnacle of Physical AI integration. They must embody: - **Bipedal locomotion**: Walking and balance on two legs - **Upper body dexterity**: Human-like manipulation capabilities - **Natural interaction**: Communication through speech, gesture, and expression - **Environmental adaptation**: Functioning in spaces designed for humans"
 },
 {
  "chapter": "Week 1",
  "week": 1,
  "title": "Introduction to Physical AI",
  "heading": "The Humanoid Robotics Landscape",
  "url": "/docs/week1/intro-physical-ai",
  "text": "Current developments in humanoid robotics include: - **Boston Dynamics Atlas**: Advanced dynamic locomotion and manipulation - **Tesla Optimus**: General-purpose humanoid for everyday tasks - **Unitree H1**: Academic and research-focused humanoid platform - **Figure AI**: Humanoid for industrial applications"
 },
 {
  "chapter": "Week 1",
  "week": 1,
  "title": "Introduction to Physical AI",
  "heading": "Weekly Hands-On Exercise",
  "url": "/docs/week1/intro-physical-ai",
  "text": "Create a simple simulation environment that demonstrates the difference between digital and physical AI: 1. Implement a basic object recognition system in a digital environment 2. Add physical constraints (gravity, collision) to the environment 3. Compare the complexity of the physical vs. digital implementation 4. Document the additional challenges introduced by physical laws"
 },
 {
  "chapter": "Week 1",
  "week": 1,
  "title": "Introduction to Physical AI",
  "heading": "Review Questions",
  "url": "/docs/week1/intro-physical-ai",
  "text": "1. What are the key differences between digital AI and Physical AI? 2. Why is embodied intelligence important for humanoid robotics? 3. What are the main challenges in transitioning from digital to physical AI? 4. How do environmental affordances influence intelligent behavior?"
 },
 {
  "chapter": "Week 1",
  "week": 1,
  "title": "Introduction to Physical AI",
  "heading": "Check Your Understanding",
  "url": "/docs/week1/intro-physical-ai",
  "text": "<Quiz quizId=\"physical-ai-intro\" questions={PHYSICAL_AI_QUIZZES['physical-ai-intro'].questions} />"
 },
 {
  "chapter": "Week 1",
  "week": 1,
  "title": "Introduction to Physical AI",
  "heading": "Further Reading",
  "url": "/docs/week1/intro-physical-ai",
  "text": "- \"Physical Intelligence: The Next Frontier in AI Research\" by Pfeifer & Bongard - \"Humanoid Robotics: A Reference\" by Veloso - \"Embodied Cognition\" by Shapiro"
 },
 {
  "chapter": "Week 10",
  "week": 10,
  "title": "Sim-to-Real Transfer: Bridging Simulation and Reality",
  "heading": "",
  "url": "/docs/week10/sim-to-real-transfer",
  "text": "This chapter focuses on sim-to-real transfer techniques, covering how to successfully deploy models trained in simulation to real robotic systems, addressing the reality gap and domain adaptation challenges."
 },
 {
  "chapter": "Week 10",
  "week": 10,
  "title": "Sim-to-Real Transfer: Bridging Simulation and Reality",
  "heading": "Learning Objectives",
  "url": "/docs/week10/sim-to-real-transfer",
  "text": "By the end of this week, you will be able to: - Understand the reality gap and domain shift challenges in robotics - Apply domain randomization techniques for robust simulation training - Implement system identification for simulation calibration - Design domain adaptation networks for sim-to-real transfer - Evaluate and validate sim-to-real transfer performance - Optimize transfer techniques for humanoid robot applications"
 },
 {
  "chapter": "Week 10",
  "week": 10,
  "title": "Sim-to-Real Transfer: Bridging Simulation and Reality",
  "heading": "Prerequisites",
  "url": "/docs/week10/sim-to-real-transfer",
  "text": "- Understanding of simulation environments (Weeks 6-9) - Knowledge of reinforcement learning (Week 8) - Basic understanding of computer vision and perception - Familiarity with neural network concepts"
 },
 {
  "chapter": "Week 10",
  "week": 10,
  "title": "Sim-to-Real Transfer: Bridging Simulation and Reality",
  "heading": "Introduction to Sim-to-Real Transfer",
  "url": "/docs/week10/sim-to-real-transfer",
  "text": "Sim-to-real transfer, also known as domain transfer, is the process of taking policies, models, or behaviors trained in simulation and successfully deploying them on real robots. This approach is crucial because: - **Safety**: Testing in simulation is safer than real-world trials - **Cost**: Simulation is significantly cheaper than real hardware - **Speed**: Simulation can run faster than real-time - **Repeatability**: Controlled conditions for consistent experiments - **Scalability**: Large-scale training is feasible in simulation However, the \"reality gap\" poses significant challenges due to differences between simulated and real environments."
 },
 {
  "chapter": "Week 10",
  "week": 10,
  "title": "Sim-to-Real Transfer: Bridging Simulation and Reality",
  "heading": "The Reality Gap Problem",
  "url": "/docs/week10/sim-to-real-transfer",
  "text": "The reality gap consists of several factors: 1. **Visual Domain Shift**: Differences in lighting, textures, colors, and sensor noise 2. **Dynamics Mismatch**: Inaccuracies in physics simulation 3. **Actuator Differences**: Real motors behave differently than simulated ones 4. **Sensor Noise**: Real sensors have noise and delays not captured in simulation 5. **Environmental Factors**: Unmodeled forces, vibrations, and disturbances ![Sim-to-real transfer and the reality gap](/img/diagrams/sim-to-real-gap.svg)"
 },
 {
  "chapter": "Week 10",
  "week": 10,
  "title": "Sim-to-Real Transfer: Bridging Simulation and Reality",
  "heading": "Domain Randomization Techniques",
  "url": "/docs/week10/sim-to-real-transfer",
  "text": "Domain randomization is a technique that increases the diversity of simulation environments to make models robust to domain shifts."
 },
 {
  "chapter": "Week 10",
  "week": 10,
  "title": "Sim-to-Real Transfer: Bridging Simulation and Reality",
  "heading": "Visual Domain Randomization",
  "url": "/docs/week10/sim-to-real-transfer",
  "text": "from typing import Dict, Tuple, Optional class VisualDomainRandomizer: def __init__(self): self.randomization_params = { 'lighting': { 'intensity_range': (0.3, 2.0), 'color_temperature_range': (3000, 8000), 'direction_variance': 0.5 }, 'textures': { 'roughness_range': (0.0, 1.0), 'metallic_range': (0.0, 1.0), 'normal_map_strength_range': (0.0, 0.5) }, 'colors': { 'hue_shift_range': (-10, 10), 'saturation_range': (0.5, 1.5), 'brightness_range': (0.7, 1.3) }, 'post_processing': { 'blur_range': (0.0, 2.0), 'noise_std_range': (0.0, 0.05), 'compression_quality_range': (50, 100) } } def randomize_image(self, image: np.ndarray) -> np.ndarray: \"\"\"Apply visual domain randomization to an image\"\"\" # Apply color adjustments randomized_image = self.randomize_colors(image) # Apply lighting effects randomized_image = self.randomize_lighting(randomized_image) # Apply noise and blur randomized_image = self.add_noise_blur(randomized_image) # Apply compression artifacts randomized_image = self.add_compression_artifacts(randomized_image) return randomized_image"
 },
 {
  "chapter": "Week 10",
  "week": 10,
  "title": "Sim-to-Real Transfer: Bridging Simulation and Reality",
  "heading": "Visual Domain Randomization",
  "url": "/docs/week10/sim-to-real-transfer",
  "text": "Apply noise and blur randomized_image = self.add_noise_blur(randomized_image) # Apply compression artifacts randomized_image = self.add_compression_artifacts(randomized_image) return randomized_image def randomize_colors(self, image: np.ndarray) -> np.ndarray: \"\"\"Randomize colors using HSV adjustments\"\"\" # Convert to HSV hsv = cv2.cvtColor(image, cv2.COLOR_RGB2HSV).astype(np.float32) # Random hue shift hue_shift = random.uniform( self.randomization_params['colors']['hue_shift_range'][0], self.randomization_params['colors']['hue_shift_range'][1] ) hsv[:, :, 0] = (hsv[:, :, 0] + hue_shift) % 180 # Random saturation adjustment sat_factor = random.uniform( self.randomization_params['colors']['saturation_range'][0], self.randomization_params['colors']['saturation_range'][1] ) hsv[:, :, 1] = np.clip(hsv[:, :, 1] * sat_factor, 0, 255) # Random brightness adjustment bright_factor = random.uniform( self.randomization_params['colors']['brightness_range'][0], self.randomization_params['colors']['brightness_range'][1] ) hsv[:, :, 2] = np.clip(hsv[:, :, 2] * bright_factor, 0, 255) # Convert back to RGB result = cv2.cvtColor(hsv.astype(np.uint8), cv2.COLOR_HSV2RGB) return result"
 },
 {
  "chapter": "Week 10",
  "week": 10,
  "title": "Sim-to-Real Transfer: Bridging Simulation and Reality",
  "heading": "Visual Domain Randomization",
  "url": "/docs/week10/sim-to-real-transfer",
  "text": ") hsv[:, :, 2] = np.clip(hsv[:, :, 2] * bright_factor, 0, 255) # Convert back to RGB result = cv2.cvtColor(hsv.astype(np.uint8), cv2.COLOR_HSV2RGB) return result def randomize_lighting(self, image: np.ndarray) -> np.ndarray: \"\"\"Randomize lighting conditions\"\"\" # Random intensity adjustment intensity = random.uniform( self.randomization_params['lighting']['intensity_range'][0], self.randomization_params['lighting']['intensity_range'][1] ) # Apply intensity adjusted = image.astype(np.float32) * intensity result = np.clip(adjusted, 0, 255).astype(np.uint8) return result def add_noise_blur(self, image: np.ndarray) -> np.ndarray: \"\"\"Add noise and blur to simulate sensor imperfections\"\"\" # Add Gaussian noise noise_std = random.uniform( self.randomization_params['post_processing']['noise_std_range'][0], self.randomization_params['post_processing']['noise_std_range'][1] ) noise = np.random.normal(0, noise_std, image.shape).astype(np.float32) noisy_image = np.clip(image.astype(np.float32) + noise * 255, 0, 255).astype(np.uint8)"
 },
 {
  "chapter": "Week 10",
  "week": 10,
  "title": "Sim-to-Real Transfer: Bridging Simulation and Reality",
  "heading": "Visual Domain Randomization",
  "url": "/docs/week10/sim-to-real-transfer",
  "text": ") noise = np.random.normal(0, noise_std, image.shape).astype(np.float32) noisy_image = np.clip(image.astype(np.float32) + noise * 255, 0, 255).astype(np.uint8) # Add blur blur_kernel = random.uniform( self.randomization_params['post_processing']['blur_range'][0], self.randomization_params['post_processing']['blur_range'][1] ) if blur_kernel > 0: kernel_size = int(blur_kernel * 2) + 1  # Ensure odd kernel size kernel_size = max(1, kernel_size)  # Minimum kernel size of 1 blurred = cv2.GaussianBlur(noisy_image, (kernel_size, kernel_size), 0) return blurred return noisy_image def add_compression_artifacts(self, image: np.ndarray) -> np.ndarray: \"\"\"Simulate JPEG compression artifacts\"\"\" quality = random.randint( self.randomization_params['post_processing']['compression_quality_range'][0], self.randomization_params['post_processing']['compression_quality_range'][1] ) # Encode and decode to simulate compression encode_param = [int(cv2.IMWRITE_JPEG_QUALITY), quality] result, encoded_img = cv2.imencode('.jpg', image, encode_param) if result: decoded_img = cv2.imdecode(encoded_img, 1) return decoded_img return image"
 },
 {
  "chapter": "Week 10",
  "week": 10,
  "title": "Sim-to-Real Transfer: Bridging Simulation and Reality",
  "heading": "Visual Domain Randomization",
  "url": "/docs/week10/sim-to-real-transfer",
  "text": "= [int(cv2.IMWRITE_JPEG_QUALITY), quality] result, encoded_img = cv2.imencode('.jpg', image, encode_param) if result: decoded_img = cv2.imdecode(encoded_img, 1) return decoded_img return image class DynamicsDomainRandomizer: \"\"\"Randomize physical parameters for robust simulation\"\"\" def __init__(self): self.params = { 'mass': {'factor_range': (0.8, 1.2)}, 'friction': {'factor_range': (0.5, 2.0)}, 'restitution': {'factor_range': (0.0, 0.5)}, 'damping': {'factor_range': (0.8, 1.2)}, 'actuator_delay': {'range': (0.0, 0.05)},  # seconds 'sensor_noise': {'std_range': (0.0, 0.1)} } def randomize_mass(self, nominal_mass: float) -> float: \"\"\"Randomize mass parameter\"\"\" factor = random.uniform( self.params['mass']['factor_range'][0], self.params['mass']['factor_range'][1] ) return nominal_mass * factor def randomize_friction(self, nominal_friction: float) -> float: \"\"\"Randomize friction coefficient\"\"\" factor = random.uniform( self.params['friction']['factor_range'][0], self.params['friction']['factor_range'][1] ) return min(nominal_friction * factor, 10.0)  # Cap at reasonable value"
 },
 {
  "chapter": "Week 10",
  "week": 10,
  "title": "Sim-to-Real Transfer: Bridging Simulation and Reality",
  "heading": "Visual Domain Randomization",
  "url": "/docs/week10/sim-to-real-transfer",
  "text": "coefficient\"\"\" factor = random.uniform( self.params['friction']['factor_range'][0], self.params['friction']['factor_range'][1] ) return min(nominal_friction * factor, 10.0)  # Cap at reasonable value def randomize_restitution(self) -> float: \"\"\"Randomize restitution (bounciness)\"\"\" return random.uniform( self.params['restitution']['factor_range'][0], self.params['restitution']['factor_range'][1] ) def get_actuator_delay(self) -> float: \"\"\"Get random actuator delay\"\"\" return random.uniform( self.params['actuator_delay']['range'][0], self.params['actuator_delay']['range'][1] ) def get_sensor_noise_std(self) -> float: \"\"\"Get random sensor noise standard deviation\"\"\" return random.uniform( self.params['sensor_noise']['std_range'][0], self.params['sensor_noise']['std_range'][1] )"
 },
 {
  "chapter": "Week 10",
  "week": 10,
  "title": "Sim-to-Real Transfer: Bridging Simulation and Reality",
  "heading": "Systematic Domain Randomization",
  "url": "/docs/week10/sim-to-real-transfer",
  "text": "from typing import List, Dict, Any class SystematicDomainRandomization: \"\"\"Systematically randomize simulation parameters\"\"\" def __init__(self, num_envs: int = 64): self.num_envs = num_envs self.visual_randomizer = VisualDomainRandomizer() self.dynamics_randomizer = DynamicsDomainRandomizer() # Store randomization values for each environment self.env_params = [{} for _ in range(num_envs)] self.current_env = 0 def setup_environments(self): \"\"\"Setup multiple environments with different randomizations\"\"\" for i in range(self.num_envs): # Visual parameters self.env_params[i]['lighting_intensity'] = random.uniform(0.3, 2.0) self.env_params[i]['texture_roughness'] = random.uniform(0.0, 1.0) # Dynamics parameters self.env_params[i]['mass_multiplier'] = random.uniform(0.8, 1.2) self.env_params[i]['friction_multiplier'] = random.uniform(0.5, 2.0) self.env_params[i]['actuator_delay'] = random.uniform(0.0, 0.05) def get_current_env_params(self) -> Dict[str, Any]: \"\"\"Get parameters for current environment\"\"\" return self.env_params[self.current_env] def switch_environment(self): \"\"\"Switch to next environment\"\"\" self.current_env = (self.current_env + 1) % self.num_envs"
 },
 {
  "chapter": "Week 10",
  "week": 10,
  "title": "Sim-to-Real Transfer: Bridging Simulation and Reality",
  "heading": "Systematic Domain Randomization",
  "url": "/docs/week10/sim-to-real-transfer",
  "text": "parameters for current environment\"\"\" return self.env_params[self.current_env] def switch_environment(self): \"\"\"Switch to next environment\"\"\" self.current_env = (self.current_env + 1) % self.num_envs class ProgressiveDomainRandomization: \"\"\"Progressive domain randomization that increases difficulty over time\"\"\" def __init__(self): self.training_step = 0 self.progression_schedule = { 0: {'range_factor': 0.0},      # No randomization initially 1000: {'range_factor': 0.2},   # 20% of full range after 1000 steps 5000: {'range_factor': 0.5},   # 50% after 5000 steps 10000: {'range_factor': 0.8},  # 80% after 10000 steps 20000: {'range_factor': 1.0}   # Full range after 20000 steps } def get_randomization_factor(self) -> float: \"\"\"Get current randomization factor based on training progress\"\"\" # Find the highest milestone that's been reached factor = 0.0 for milestone, params in sorted(self.progression_schedule.items()): if self.training_step >= milestone: factor = params['range_factor'] return factor def update_training_step(self, step: int): \"\"\"Update current training step\"\"\" self.training_step = step"
 },
 {
  "chapter": "Week 10",
  "week": 10,
  "title": "Sim-to-Real Transfer: Bridging Simulation and Reality",
  "heading": "Systematic Domain Randomization",
  "url": "/docs/week10/sim-to-real-transfer",
  "text": "if self.training_step >= milestone: factor = params['range_factor'] return factor def update_training_step(self, step: int): \"\"\"Update current training step\"\"\" self.training_step = step def apply_progressive_randomization(self, base_params: Dict[str, float]) -> Dict[str, float]: \"\"\"Apply progressive domain randomization\"\"\" factor = self.get_randomization_factor() randomized_params = {} for param_name, base_value in base_params.items(): # Calculate randomization range based on factor if 'friction' in param_name: rand_range = (0.5, 2.0)  # Friction multiplier range elif 'mass' in param_name: rand_range = (0.8, 1.2)  # Mass multiplier range else: rand_range = (0.9, 1.1)  # General multiplier range # Calculate effective range based on progression effective_range = 1.0 + factor * (rand_range[1] - 1.0) effective_range_min = 1.0 - factor * (1.0 - rand_range[0]) multiplier = random.uniform(effective_range_min, effective_range) randomized_params[param_name] = base_value * multiplier return randomized_params"
 },
 {
  "chapter": "Week 10",
  "week": 10,
  "title": "Sim-to-Real Transfer: Bridging Simulation and Reality",
  "heading": "System Identification for Simulation Calibration",
  "url": "/docs/week10/sim-to-real-transfer",
  "text": "System identification involves characterizing the real robot's dynamics to calibrate the simulation. from scipy.optimize import minimize from sklearn.linear_model import LinearRegression from typing import Tuple, Dict, List class SystemIdentifier: \"\"\"System identification for robot dynamics calibration\"\"\" def __init__(self): self.identification_data = { 'inputs': [],      # Applied forces/torques 'outputs': [],     # Observed positions/velocities 'timestamps': [] } self.identified_params = {} self.simulation_params = {} def collect_identification_data(self, inputs: np.ndarray, outputs: np.ndarray, timestamps: np.ndarray): \"\"\"Collect data for system identification\"\"\" self.identification_data['inputs'].extend(inputs.tolist()) self.identification_data['outputs'].extend(outputs.tolist()) self.identification_data['timestamps'].extend(timestamps.tolist()) def identify_mass_matrix(self) -> np.ndarray: \"\"\"Identify mass matrix using least squares\"\"\" # Collect input-output data pairs U = np.array(self.identification_data['inputs']) Y = np.array(self.identification_data['outputs'])"
 },
 {
  "chapter": "Week 10",
  "week": 10,
  "title": "Sim-to-Real Transfer: Bridging Simulation and Reality",
  "heading": "System Identification for Simulation Calibration",
  "url": "/docs/week10/sim-to-real-transfer",
  "text": "-> np.ndarray: \"\"\"Identify mass matrix using least squares\"\"\" # Collect input-output data pairs U = np.array(self.identification_data['inputs']) Y = np.array(self.identification_data['outputs']) # For mass identification, we can use force-acceleration relationship # F = M * a => M = F / a (for single DOF) # For multi-DOF: Y = U * M^(-1) => M^(-1) = (U^T * U)^(-1) * U^T * Y if U.shape[0] < U.shape[1]: raise ValueError(\"Need more data points than parameters\") # Solve for inverse mass matrix try: U_pinv = np.linalg.pinv(U) Minv = U_pinv @ Y M = np.linalg.inv(Minv) self.identified_params['mass_matrix'] = M return M except np.linalg.LinAlgError: print(\"Matrix inversion failed, using pseudo-inverse\") Minv = np.linalg.pinv(U) @ Y M = np.linalg.pinv(Minv) self.identified_params['mass_matrix'] = M return M def identify_friction_parameters(self) -> Dict[str, float]: \"\"\"Identify friction parameters (static and dynamic)\"\"\" # Collect data during slow movements to isolate friction velocities = [] required_torques = [] for i in range(len(self.identification_data['inputs']) - 1): dt = (self.identification_data['timestamps'][i+1] - self.identification_data['timestamps'][i])"
 },
 {
  "chapter": "Week 10",
  "week": 10,
  "title": "Sim-to-Real Transfer: Bridging Simulation and Reality",
  "heading": "System Identification for Simulation Calibration",
  "url": "/docs/week10/sim-to-real-transfer",
  "text": "velocities = [] required_torques = [] for i in range(len(self.identification_data['inputs']) - 1): dt = (self.identification_data['timestamps'][i+1] - self.identification_data['timestamps'][i]) if dt > 0: vel = (self.identification_data['outputs'][i+1][0] - self.identification_data['outputs'][i][0]) / dt velocities.append(abs(vel)) required_torques.append(abs(self.identification_data['inputs'][i][0])) velocities = np.array(velocities) torques = np.array(required_torques) # Friction model: tau = tau_static_sign + B * v (Coulomb + viscous) # For low velocities, tau ≈ tau_static (approximately) low_vel_indices = velocities < 0.01 if np.sum(low_vel_indices) > 0: static_friction = np.mean(torques[low_vel_indices]) else: static_friction = 0.0 # For higher velocities, fit linear model to get viscous friction high_vel_indices = velocities > 0.05 if np.sum(high_vel_indices) > 1: vel_high = velocities[high_vel_indices] tau_high = torques[high_vel_indices] # Fit: tau = tau_static + B * v # We already estimated tau_static, so: B = (tau - tau_static) / v B = np.mean((tau_high - static_friction) / vel_high) else: B = 0.0"
 },
 {
  "chapter": "Week 10",
  "week": 10,
  "title": "Sim-to-Real Transfer: Bridging Simulation and Reality",
  "heading": "System Identification for Simulation Calibration",
  "url": "/docs/week10/sim-to-real-transfer",
  "text": "= torques[high_vel_indices] # Fit: tau = tau_static + B * v # We already estimated tau_static, so: B = (tau - tau_static) / v B = np.mean((tau_high - static_friction) / vel_high) else: B = 0.0 friction_params = { 'static_friction': static_friction, 'viscous_friction': B, 'friction_model': 'coulomb_viscous' } self.identified_params['friction'] = friction_params return friction_params def identify_actuator_dynamics(self) -> Dict[str, float]: \"\"\"Identify actuator dynamics (delay, bandwidth, saturation)\"\"\" # Analyze step response data input_changes = [] output_delays = [] for i in range(len(self.identification_data['inputs']) - 1): input_change = (np.array(self.identification_data['inputs'][i+1]) - np.array(self.identification_data['inputs'][i])) output_change = (np.array(self.identification_data['outputs'][i+1]) - np.array(self.identification_data['outputs'][i])) if np.linalg.norm(input_change) > 0.1:  # Significant input change dt = (self.identification_data['timestamps'][i+1] - self.identification_data['timestamps'][i]) input_changes.append(input_change) output_delays.append(dt)"
 },
 {
  "chapter": "Week 10",
  "week": 10,
  "title": "Sim-to-Real Transfer: Bridging Simulation and Reality",
  "heading": "System Identification for Simulation Calibration",
  "url": "/docs/week10/sim-to-real-transfer",
  "text": "> 0.1:  # Significant input change dt = (self.identification_data['timestamps'][i+1] - self.identification_data['timestamps'][i]) input_changes.append(input_change) output_delays.append(dt) if input_changes: # Estimate delay as average delay between input and output avg_delay = np.mean(output_delays) if output_delays else 0.0 # Estimate actuator bandwidth from frequency response # (would need sinusoidal input data for proper identification) bandwidth = 10.0  # Hz — example value; identify it from sinusoidal input data actuator_params = { 'delay': avg_delay, 'bandwidth': bandwidth, 'saturation_limit': 100.0  # Nm — example value; measure it from the actuator datasheet or step-response tests } self.identified_params['actuator_dynamics'] = actuator_params return actuator_params return {} def calibrate_simulation(self, sim_robot) -> bool: \"\"\"Calibrate simulation parameters based on identified real parameters\"\"\" if not self.identified_params: print(\"No identified parameters available for calibration\") return False # Update simulation with identified parameters if 'mass_matrix' in self.identified_params: sim_robot.set_mass_matrix(self.identified_params['mass_matrix'])"
 },
 {
  "chapter": "Week 10",
  "week": 10,
  "title": "Sim-to-Real Transfer: Bridging Simulation and Reality",
  "heading": "System Identification for Simulation Calibration",
  "url": "/docs/week10/sim-to-real-transfer",
  "text": "available for calibration\") return False # Update simulation with identified parameters if 'mass_matrix' in self.identified_params: sim_robot.set_mass_matrix(self.identified_params['mass_matrix']) if 'friction' in self.identified_params: friction_params = self.identified_params['friction'] sim_robot.set_friction_coefficients( static=friction_params['static_friction'], viscous=friction_params['viscous_friction'] ) if 'actuator_dynamics' in self.identified_params: actuator_params = self.identified_params['actuator_dynamics'] sim_robot.set_actuator_dynamics( delay=actuator_params['delay'], bandwidth=actuator_params['bandwidth'], saturation_limit=actuator_params['saturation_limit'] ) print(\"Simulation calibrated with identified parameters\") return True class SimulationCalibrator: \"\"\"Complete simulation calibration pipeline\"\"\" def __init__(self): self.system_identifier = SystemIdentifier() self.parameter_optimizer = ParameterOptimizer() def calibrate_with_multiple_trials(self, real_robot, sim_robot, excitation_signals: List[np.ndarray]): \"\"\"Calibrate using multiple excitation trials\"\"\" all_identified_params = []"
 },
 {
  "chapter": "Week 10",
  "week": 10,
  "title": "Sim-to-Real Transfer: Bridging Simulation and Reality",
  "heading": "System Identification for Simulation Calibration",
  "url": "/docs/week10/sim-to-real-transfer",
  "text": "ParameterOptimizer() def calibrate_with_multiple_trials(self, real_robot, sim_robot, excitation_signals: List[np.ndarray]): \"\"\"Calibrate using multiple excitation trials\"\"\" all_identified_params = [] for trial, signal in enumerate(excitation_signals): print(f\"Running excitation trial {trial + 1}/{len(excitation_signals)}\") # Apply excitation signal to real robot real_inputs, real_outputs, real_timestamps = self.apply_excitation( real_robot, signal ) # Collect data self.system_identifier.collect_identification_data( real_inputs, real_outputs, real_timestamps ) # Identify parameters from all trials mass_matrix = self.system_identifier.identify_mass_matrix() friction_params = self.system_identifier.identify_friction_parameters() actuator_params = self.system_identifier.identify_actuator_dynamics() # Calibrate simulation success = self.system_identifier.calibrate_simulation(sim_robot) return success def apply_excitation(self, robot, signal: np.ndarray) -> Tuple[np.ndarray, np.ndarray, np.ndarray]: \"\"\"Apply excitation signal and collect response data\"\"\" inputs = [] outputs = [] timestamps = [] for i, cmd in enumerate(signal): # Apply command robot.apply_command(cmd)"
 },
 {
  "chapter": "Week 10",
  "week": 10,
  "title": "Sim-to-Real Transfer: Bridging Simulation and Reality",
  "heading": "System Identification for Simulation Calibration",
  "url": "/docs/week10/sim-to-real-transfer",
  "text": "np.ndarray, np.ndarray]: \"\"\"Apply excitation signal and collect response data\"\"\" inputs = [] outputs = [] timestamps = [] for i, cmd in enumerate(signal): # Apply command robot.apply_command(cmd) # Measure response output = robot.get_state() timestamp = robot.get_time() inputs.append(cmd) outputs.append(output) timestamps.append(timestamp) # Small delay to allow system to respond robot.sleep(0.001) return np.array(inputs), np.array(outputs), np.array(timestamps)"
 },
 {
  "chapter": "Week 10",
  "week": 10,
  "title": "Sim-to-Real Transfer: Bridging Simulation and Reality",
  "heading": "Domain Adaptation Networks",
  "url": "/docs/week10/sim-to-real-transfer",
  "text": "Domain adaptation networks learn to map between simulation and real-world representations. from torch.utils.data import DataLoader, TensorDataset from typing import Tuple, Optional class DomainAdaptationNetwork(nn.Module): \"\"\"Neural network for domain adaptation between sim and real\"\"\" def __init__(self, input_dim: int, hidden_dim: int = 256, output_dim: int = None): super(DomainAdaptationNetwork, self).__init__() if output_dim is None: output_dim = input_dim # Encoder to extract domain-invariant features self.encoder = nn.Sequential( nn.Linear(input_dim, hidden_dim), nn.ReLU(), nn.Linear(hidden_dim, hidden_dim // 2), nn.ReLU(), nn.Linear(hidden_dim // 2, hidden_dim // 4), ) # Separate decoders for sim-to-real and real-to-sim self.sim_to_real_decoder = nn.Sequential( nn.Linear(hidden_dim // 4, hidden_dim // 2), nn.ReLU(), nn.Linear(hidden_dim // 2, hidden_dim), nn.ReLU(), nn.Linear(hidden_dim, output_dim), ) self.real_to_sim_decoder = nn.Sequential( nn.Linear(hidden_dim // 4, hidden_dim // 2), nn.ReLU(), nn.Linear(hidden_dim // 2, hidden_dim), nn.ReLU(), nn.Linear(hidden_dim, output_dim), )"
 },
 {
  "chapter": "Week 10",
  "week": 10,
  "title": "Sim-to-Real Transfer: Bridging Simulation and Reality",
  "heading": "Domain Adaptation Networks",
  "url": "/docs/week10/sim-to-real-transfer",
  "text": ") self.real_to_sim_decoder = nn.Sequential( nn.Linear(hidden_dim // 4, hidden_dim // 2), nn.ReLU(), nn.Linear(hidden_dim // 2, hidden_dim), nn.ReLU(), nn.Linear(hidden_dim, output_dim), ) # Domain classifier to encourage domain-invariant features self.domain_classifier = nn.Sequential( nn.Linear(hidden_dim // 4, 64), nn.ReLU(), nn.Linear(64, 32), nn.ReLU(), nn.Linear(32, 2),  # Binary classification: sim vs real ) def forward(self, x: torch.Tensor, domain: str = 'sim_to_real') -> torch.Tensor: \"\"\"Forward pass through domain adaptation network\"\"\" # Encode to domain-invariant features encoded = self.encoder(x) if domain == 'sim_to_real': return self.sim_to_real_decoder(encoded) elif domain == 'real_to_sim': return self.real_to_sim_decoder(encoded) else: raise ValueError(f\"Unknown domain: {domain}\") def classify_domain(self, x: torch.Tensor) -> torch.Tensor: \"\"\"Classify whether input is from sim or real domain\"\"\" encoded = self.encoder(x) return self.domain_classifier(encoded)"
 },
 {
  "chapter": "Week 10",
  "week": 10,
  "title": "Sim-to-Real Transfer: Bridging Simulation and Reality",
  "heading": "Domain Adaptation Networks",
  "url": "/docs/week10/sim-to-real-transfer",
  "text": "domain: {domain}\") def classify_domain(self, x: torch.Tensor) -> torch.Tensor: \"\"\"Classify whether input is from sim or real domain\"\"\" encoded = self.encoder(x) return self.domain_classifier(encoded) class AdversarialDomainAdaptation: \"\"\"Adversarial domain adaptation using domain confusion\"\"\" def __init__(self, input_dim: int, hidden_dim: int = 256): self.device = torch.device('cuda' if torch.cuda.is_available() else 'cpu') # Domain adaptation network self.da_network = DomainAdaptationNetwork(input_dim, hidden_dim).to(self.device) # Optimizers self.feature_extractor_opt = torch.optim.Adam( list(self.da_network.encoder.parameters()) + list(self.da_network.sim_to_real_decoder.parameters()) + list(self.da_network.real_to_sim_decoder.parameters()), lr=1e-4 ) self.domain_classifier_opt = torch.optim.Adam( self.da_network.domain_classifier.parameters(), lr=1e-4 ) # Loss functions self.mse_loss = nn.MSELoss() self.cross_entropy = nn.CrossEntropyLoss() self.adv_weight = 0.5  # Weight for adversarial loss"
 },
 {
  "chapter": "Week 10",
  "week": 10,
  "title": "Sim-to-Real Transfer: Bridging Simulation and Reality",
  "heading": "Domain Adaptation Networks",
  "url": "/docs/week10/sim-to-real-transfer",
  "text": "self.da_network.domain_classifier.parameters(), lr=1e-4 ) # Loss functions self.mse_loss = nn.MSELoss() self.cross_entropy = nn.CrossEntropyLoss() self.adv_weight = 0.5  # Weight for adversarial loss def train_step(self, sim_data: torch.Tensor, real_data: torch.Tensor) -> Dict[str, float]: \"\"\"Single training step for adversarial domain adaptation\"\"\" sim_data = sim_data.to(self.device) real_data = real_data.to(self.device) # Create domain labels (0 for sim, 1 for real) sim_labels = torch.zeros(sim_data.size(0), dtype=torch.long, device=self.device) real_labels = torch.ones(real_data.size(0), dtype=torch.long, device=self.device) losses = {} # Step 1: Train domain classifier to distinguish domains self.domain_classifier_opt.zero_grad() # Classify sim data sim_encoded = self.da_network.encoder(sim_data) sim_domain_logits = self.da_network.domain_classifier(sim_encoded) # Classify real data real_encoded = self.da_network.encoder(real_data.detach())  # Detach to prevent gradient flow real_domain_logits = self.da_network.domain_classifier(real_encoded)"
 },
 {
  "chapter": "Week 10",
  "week": 10,
  "title": "Sim-to-Real Transfer: Bridging Simulation and Reality",
  "heading": "Domain Adaptation Networks",
  "url": "/docs/week10/sim-to-real-transfer",
  "text": "# Classify real data real_encoded = self.da_network.encoder(real_data.detach())  # Detach to prevent gradient flow real_domain_logits = self.da_network.domain_classifier(real_encoded) # Domain classification loss domain_loss = (self.cross_entropy(sim_domain_logits, sim_labels) + self.cross_entropy(real_domain_logits, real_labels)) domain_loss.backward() self.domain_classifier_opt.step() # Step 2: Train feature extractor to confuse domain classifier self.feature_extractor_opt.zero_grad() # Get encoded features sim_encoded_adv = self.da_network.encoder(sim_data) real_encoded_adv = self.da_network.encoder(real_data) # Domain confusion loss (try to fool classifier) sim_domain_logits_adv = self.da_network.domain_classifier(sim_encoded_adv) real_domain_logits_adv = self.da_network.domain_classifier(real_encoded_adv) # Target domain: try to make both look like \"mixed\" domain # Use soft labels to encourage domain confusion soft_sim_target = torch.ones(sim_data.size(0), 2, device=self.device) * 0.5 soft_real_target = torch.ones(real_data.size(0), 2, device=self.device) * 0.5"
 },
 {
  "chapter": "Week 10",
  "week": 10,
  "title": "Sim-to-Real Transfer: Bridging Simulation and Reality",
  "heading": "Domain Adaptation Networks",
  "url": "/docs/week10/sim-to-real-transfer",
  "text": "Use soft labels to encourage domain confusion soft_sim_target = torch.ones(sim_data.size(0), 2, device=self.device) * 0.5 soft_real_target = torch.ones(real_data.size(0), 2, device=self.device) * 0.5 # Use MSE loss for soft targets domain_confusion_loss = (F.mse_loss(F.softmax(sim_domain_logits_adv, dim=1), soft_sim_target) + F.mse_loss(F.softmax(real_domain_logits_adv, dim=1), soft_real_target)) # Reconstruction loss (cycle consistency) sim_to_real = self.da_network(sim_data, 'sim_to_real') real_to_sim = self.da_network(real_data, 'real_to_sim') cycle_sim = self.da_network(sim_to_real, 'real_to_sim') cycle_real = self.da_network(real_to_sim, 'sim_to_real') reconstruction_loss = (self.mse_loss(cycle_sim, sim_data) + self.mse_loss(cycle_real, real_data)) # Total loss total_loss = (reconstruction_loss + self.adv_weight * domain_confusion_loss) total_loss.backward() self.feature_extractor_opt.step() losses = { 'domain_loss': domain_loss.item(), 'domain_confusion_loss': domain_confusion_loss.item(), 'reconstruction_loss': reconstruction_loss.item(), 'total_loss': total_loss.item() } return losses"
 },
 {
  "chapter": "Week 10",
  "week": 10,
  "title": "Sim-to-Real Transfer: Bridging Simulation and Reality",
  "heading": "Domain Adaptation Networks",
  "url": "/docs/week10/sim-to-real-transfer",
  "text": "losses = { 'domain_loss': domain_loss.item(), 'domain_confusion_loss': domain_confusion_loss.item(), 'reconstruction_loss': reconstruction_loss.item(), 'total_loss': total_loss.item() } return losses def adapt_data(self, data: torch.Tensor, source_domain: str, target_domain: str) -> torch.Tensor: \"\"\"Adapt data from source domain to target domain\"\"\" self.da_network.eval() with torch.no_grad(): if source_domain == 'sim' and target_domain == 'real': return self.da_network(data, 'sim_to_real') elif source_domain == 'real' and target_domain == 'sim': return self.da_network(data, 'real_to_sim') else: return data  # No adaptation needed"
 },
 {
  "chapter": "Week 10",
  "week": 10,
  "title": "Sim-to-Real Transfer: Bridging Simulation and Reality",
  "heading": "Reinforcement Learning for Robust Policies",
  "url": "/docs/week10/sim-to-real-transfer",
  "text": "Making policies robust to domain shifts through RL techniques: from typing import Tuple, Dict, Any class DomainRobustPolicy(nn.Module): \"\"\"Policy network designed to be robust to domain shifts\"\"\" def __init__(self, state_dim: int, action_dim: int, hidden_dim: int = 256): super(DomainRobustPolicy, self).__init__() # Shared feature extractor self.feature_extractor = nn.Sequential( nn.Linear(state_dim, hidden_dim), nn.ReLU(), nn.Linear(hidden_dim, hidden_dim), nn.ReLU(), nn.Linear(hidden_dim, hidden_dim // 2), nn.ReLU(), ) # Domain-specific normalization layers to handle different input distributions self.sim_norm = nn.BatchNorm1d(hidden_dim // 2) self.real_norm = nn.BatchNorm1d(hidden_dim // 2) # Policy head self.policy_head = nn.Sequential( nn.Linear(hidden_dim // 2, hidden_dim // 2), nn.ReLU(), nn.Linear(hidden_dim // 2, hidden_dim // 4), nn.ReLU(), nn.Linear(hidden_dim // 4, action_dim), nn.Tanh()  # Actions are bounded ) # Domain discriminator to encourage domain-invariant representations self.domain_discriminator = nn.Sequential( nn.Linear(hidden_dim // 2, 64), nn.ReLU(), nn.Linear(64, 32), nn.ReLU(), nn.Linear(32, 1), nn.Sigmoid() )"
 },
 {
  "chapter": "Week 10",
  "week": 10,
  "title": "Sim-to-Real Transfer: Bridging Simulation and Reality",
  "heading": "Reinforcement Learning for Robust Policies",
  "url": "/docs/week10/sim-to-real-transfer",
  "text": "to encourage domain-invariant representations self.domain_discriminator = nn.Sequential( nn.Linear(hidden_dim // 2, 64), nn.ReLU(), nn.Linear(64, 32), nn.ReLU(), nn.Linear(32, 1), nn.Sigmoid() ) def forward(self, state: torch.Tensor, domain: str = 'sim') -> torch.Tensor: \"\"\"Forward pass with domain-specific normalization\"\"\" features = self.feature_extractor(state) # Apply domain-specific normalization if domain == 'sim': normalized_features = self.sim_norm(features) else:  # real normalized_features = self.real_norm(features) action = self.policy_head(normalized_features) return action def get_features(self, state: torch.Tensor) -> torch.Tensor: \"\"\"Extract features for domain discrimination\"\"\" features = self.feature_extractor(state) return features class RobustRLTrainer: \"\"\"Trainer for domain-robust reinforcement learning\"\"\" def __init__(self, policy: DomainRobustPolicy, learning_rate: float = 3e-4): self.device = torch.device('cuda' if torch.cuda.is_available() else 'cpu') self.policy = policy.to(self.device) # Optimizers self.policy_opt = torch.optim.Adam(policy.parameters(), lr=learning_rate) # Loss functions self.mse_loss = nn.MSELoss()"
 },
 {
  "chapter": "Week 10",
  "week": 10,
  "title": "Sim-to-Real Transfer: Bridging Simulation and Reality",
  "heading": "Reinforcement Learning for Robust Policies",
  "url": "/docs/week10/sim-to-real-transfer",
  "text": "else 'cpu') self.policy = policy.to(self.device) # Optimizers self.policy_opt = torch.optim.Adam(policy.parameters(), lr=learning_rate) # Loss functions self.mse_loss = nn.MSELoss() # Training parameters self.domain_confusion_weight = 0.1 self.action_regularization_weight = 0.01 def compute_domain_confusion_loss(self, sim_features: torch.Tensor, real_features: torch.Tensor) -> torch.Tensor: \"\"\"Compute loss to encourage domain-invariant features\"\"\" # Discriminator should output 0.5 for both domains (can't distinguish) sim_domain_pred = self.policy.domain_discriminator(sim_features) real_domain_pred = self.policy.domain_discriminator(real_features) # Target: both should be 0.5 (domain confusion) target = torch.ones_like(sim_domain_pred) * 0.5 domain_confusion_loss = (self.mse_loss(sim_domain_pred, target) + self.mse_loss(real_domain_pred, target)) return domain_confusion_loss"
 },
 {
  "chapter": "Week 10",
  "week": 10,
  "title": "Sim-to-Real Transfer: Bridging Simulation and Reality",
  "heading": "Reinforcement Learning for Robust Policies",
  "url": "/docs/week10/sim-to-real-transfer",
  "text": "confusion) target = torch.ones_like(sim_domain_pred) * 0.5 domain_confusion_loss = (self.mse_loss(sim_domain_pred, target) + self.mse_loss(real_domain_pred, target)) return domain_confusion_loss def train_step(self, sim_batch: Dict[str, torch.Tensor], real_batch: Dict[str, torch.Tensor]) -> Dict[str, float]: \"\"\"Single training step with both sim and real data\"\"\" # Move data to device sim_states = sim_batch['states'].to(self.device) sim_actions = sim_batch['actions'].to(self.device) sim_rewards = sim_batch['rewards'].to(self.device) real_states = real_batch['states'].to(self.device) real_actions = real_batch['actions'].to(self.device) real_rewards = real_batch['rewards'].to(self.device) losses = {} # Compute features for domain confusion sim_features = self.policy.get_features(sim_states) real_features = self.policy.get_features(real_states) # Compute domain confusion loss domain_confusion_loss = self.compute_domain_confusion_loss(sim_features, real_features) # Compute policy losses on both domains sim_policy_loss = self.mse_loss( self.policy(sim_states, 'sim'), sim_actions ) real_policy_loss = self.mse_loss( self.policy(real_states, 'real'), real_actions )"
 },
 {
  "chapter": "Week 10",
  "week": 10,
  "title": "Sim-to-Real Transfer: Bridging Simulation and Reality",
  "heading": "Reinforcement Learning for Robust Policies",
  "url": "/docs/week10/sim-to-real-transfer",
  "text": "Compute policy losses on both domains sim_policy_loss = self.mse_loss( self.policy(sim_states, 'sim'), sim_actions ) real_policy_loss = self.mse_loss( self.policy(real_states, 'real'), real_actions ) # Action regularization (encourage smooth actions) sim_smooth_actions = self.policy(sim_states, 'sim') real_smooth_actions = self.policy(real_states, 'real') action_reg_loss = (torch.mean(torch.abs(sim_smooth_actions)) + torch.mean(torch.abs(real_smooth_actions))) # Total loss total_loss = (sim_policy_loss + real_policy_loss + self.domain_confusion_weight * domain_confusion_loss + self.action_regularization_weight * action_reg_loss) # Backpropagate self.policy_opt.zero_grad() total_loss.backward() self.policy_opt.step() losses = { 'sim_policy_loss': sim_policy_loss.item(), 'real_policy_loss': real_policy_loss.item(), 'domain_confusion_loss': domain_confusion_loss.item(), 'action_reg_loss': action_regusion_loss.item(), 'total_loss': total_loss.item() } return losses def create_adaptive_training_pipeline(): \"\"\"Create a complete adaptive training pipeline\"\"\""
 },
 {
  "chapter": "Week 10",
  "week": 10,
  "title": "Sim-to-Real Transfer: Bridging Simulation and Reality",
  "heading": "Reinforcement Learning for Robust Policies",
  "url": "/docs/week10/sim-to-real-transfer",
  "text": "'action_reg_loss': action_regusion_loss.item(), 'total_loss': total_loss.item() } return losses def create_adaptive_training_pipeline(): \"\"\"Create a complete adaptive training pipeline\"\"\" # 1. Initialize domain randomization visual_randomizer = VisualDomainRandomizer() dynamics_randomizer = DynamicsDomainRandomizer() prog_randomizer = ProgressiveDomainRandomization() # 2. Initialize domain adaptation network da_network = AdversarialDomainAdaptation(input_dim=256) # 3. Initialize robust policy policy = DomainRobustPolicy(state_dim=64, action_dim=8)  # Example dimensions trainer = RobustRLTrainer(policy) return { 'visual_randomizer': visual_randomizer, 'dynamics_randomizer': dynamics_randomizer, 'prog_randomizer': prog_randomizer, 'domain_adapter': da_network, 'robust_policy': policy, 'trainer': trainer }"
 },
 {
  "chapter": "Week 10",
  "week": 10,
  "title": "Sim-to-Real Transfer: Bridging Simulation and Reality",
  "heading": "Humanoid-Specific Sim-to-Real Considerations",
  "url": "/docs/week10/sim-to-real-transfer",
  "text": "Special considerations for humanoid robot applications: class HumanoidSimToRealAdapter: \"\"\"Specialized adapter for humanoid robot sim-to-real transfer\"\"\" def __init__(self): # Humanoid-specific parameters self.com_height = 0.8  # Center of mass height (meters) self.step_length = 0.3  # Typical step length (meters) self.leg_length = 0.8   # Leg length (meters) # Balance-related parameters self.zmp_margin = 0.05  # Zero Moment Point safety margin self.com_height_tolerance = 0.1  # Acceptable CoM height variation # Domain adaptation for humanoid-specific features self.balance_adaptation_net = self._build_balance_adaptation_network() self.gait_adaptation_net = self._build_gait_adaptation_network() def _build_balance_adaptation_network(self): \"\"\"Build network for adapting balance control between sim and real\"\"\" return nn.Sequential( nn.Linear(12, 64),  # 6 DOF CoM pos/vel + 6 IMU readings nn.ReLU(), nn.Linear(64, 32), nn.ReLU(), nn.Linear(32, 6),   # Adapted CoM pos/vel )"
 },
 {
  "chapter": "Week 10",
  "week": 10,
  "title": "Sim-to-Real Transfer: Bridging Simulation and Reality",
  "heading": "Humanoid-Specific Sim-to-Real Considerations",
  "url": "/docs/week10/sim-to-real-transfer",
  "text": "control between sim and real\"\"\" return nn.Sequential( nn.Linear(12, 64),  # 6 DOF CoM pos/vel + 6 IMU readings nn.ReLU(), nn.Linear(64, 32), nn.ReLU(), nn.Linear(32, 6),   # Adapted CoM pos/vel ) def _build_gait_adaptation_network(self): \"\"\"Build network for adapting gait patterns\"\"\" return nn.Sequential( nn.Linear(8, 32),   # 4 joint angles * 2 legs nn.ReLU(), nn.Linear(32, 16), nn.ReLU(), nn.Linear(16, 8),   # Adapted joint angles ) def adapt_balance_control(self, sim_balance_state: np.ndarray, real_sensor_data: Dict) -> np.ndarray: \"\"\"Adapt balance control from simulation to real robot\"\"\" # Combine sim balance state with real sensor data combined_input = self._prepare_balance_input(sim_balance_state, real_sensor_data) # Apply domain adaptation adapted_state = self.balance_adaptation_net( torch.FloatTensor(combined_input).unsqueeze(0) ).detach().numpy() return adapted_state[0] def adapt_gait_pattern(self, sim_gait_params: Dict[str, float], real_robot_state: Dict) -> Dict[str, float]: \"\"\"Adapt gait parameters from simulation to real robot\"\"\" # Extract relevant features input_features = self._extract_gait_features(sim_gait_params, real_robot_state)"
 },
 {
  "chapter": "Week 10",
  "week": 10,
  "title": "Sim-to-Real Transfer: Bridging Simulation and Reality",
  "heading": "Humanoid-Specific Sim-to-Real Considerations",
  "url": "/docs/week10/sim-to-real-transfer",
  "text": "Dict) -> Dict[str, float]: \"\"\"Adapt gait parameters from simulation to real robot\"\"\" # Extract relevant features input_features = self._extract_gait_features(sim_gait_params, real_robot_state) # Apply adaptation adapted_features = self.gait_adaptation_net( torch.FloatTensor(input_features).unsqueeze(0) ).detach().numpy() # Convert back to gait parameters adapted_params = self._features_to_gait_params(adapted_features[0], real_robot_state) return adapted_params def _prepare_balance_input(self, sim_state: np.ndarray, real_data: Dict) -> np.ndarray: \"\"\"Prepare input combining sim and real data for balance adaptation\"\"\" # Simulated CoM state: [x, y, z, vx, vy, vz] sim_com = sim_state[:6] # Real sensor data: IMU readings, joint angles, etc. real_imu = np.array([ real_data.get('roll', 0), real_data.get('pitch', 0), real_data.get('yaw', 0), real_data.get('angular_vel_x', 0), real_data.get('angular_vel_y', 0), real_data.get('angular_vel_z', 0) ]) # Combine features combined = np.concatenate([sim_com, real_imu]) return combined def _extract_gait_features(self, sim_params: Dict, real_state: Dict) -> np.ndarray: \"\"\"Extract features for gait adaptation\"\"\" features = []"
 },
 {
  "chapter": "Week 10",
  "week": 10,
  "title": "Sim-to-Real Transfer: Bridging Simulation and Reality",
  "heading": "Humanoid-Specific Sim-to-Real Considerations",
  "url": "/docs/week10/sim-to-real-transfer",
  "text": "= np.concatenate([sim_com, real_imu]) return combined def _extract_gait_features(self, sim_params: Dict, real_state: Dict) -> np.ndarray: \"\"\"Extract features for gait adaptation\"\"\" features = [] # Simulated gait parameters features.extend([ sim_params.get('swing_height', 0.1), sim_params.get('step_length', 0.3), sim_params.get('stance_duration', 0.5), sim_params.get('swing_duration', 0.3) ]) # Real robot state for adaptation features.extend([ real_state.get('com_height', 0.8), real_state.get('pelvis_orientation', 0), real_state.get('current_speed', 0), real_state.get('terrain_inclination', 0) ]) return np.array(features) def _features_to_gait_params(self, adapted_features: np.ndarray, real_state: Dict) -> Dict[str, float]: \"\"\"Convert adapted features back to gait parameters\"\"\" return { 'swing_height': adapted_features[0], 'step_length': adapted_features[1], 'stance_duration': adapted_features[2], 'swing_duration': adapted_features[3], 'hip_pitch_offset': adapted_features[4], 'knee_angle_offset': adapted_features[5], 'ankle_correction': adapted_features[6], 'pelvis_leveling': adapted_features[7] }"
 },
 {
  "chapter": "Week 10",
  "week": 10,
  "title": "Sim-to-Real Transfer: Bridging Simulation and Reality",
  "heading": "Humanoid-Specific Sim-to-Real Considerations",
  "url": "/docs/week10/sim-to-real-transfer",
  "text": "adapted_features[3], 'hip_pitch_offset': adapted_features[4], 'knee_angle_offset': adapted_features[5], 'ankle_correction': adapted_features[6], 'pelvis_leveling': adapted_features[7] } def validate_humanoid_transfer(self, sim_policy, real_robot) -> Dict[str, float]: \"\"\"Validate humanoid-specific sim-to-real transfer\"\"\" metrics = {} # Test balance stability balance_success = self._test_balance_transfer(sim_policy, real_robot) metrics['balance_success_rate'] = balance_success # Test gait stability gait_success = self._test_gait_transfer(sim_policy, real_robot) metrics['gait_success_rate'] = gait_success # Test obstacle negotiation obstacle_success = self._test_obstacle_transfer(sim_policy, real_robot) metrics['obstacle_success_rate'] = obstacle_success # Overall success metric metrics['overall_success'] = np.mean([ balance_success, gait_success, obstacle_success ]) return metrics def _test_balance_transfer(self, sim_policy, real_robot) -> float: \"\"\"Test if adapted balance control works on real robot. Example success rate for illustration — a real test runs the adapted policy on the robot and measures how often it stays balanced. \"\"\" return 0.85  # 85% success rate (example)"
 },
 {
  "chapter": "Week 10",
  "week": 10,
  "title": "Sim-to-Real Transfer: Bridging Simulation and Reality",
  "heading": "Humanoid-Specific Sim-to-Real Considerations",
  "url": "/docs/week10/sim-to-real-transfer",
  "text": "works on real robot. Example success rate for illustration — a real test runs the adapted policy on the robot and measures how often it stays balanced. \"\"\" return 0.85  # 85% success rate (example) def _test_gait_transfer(self, sim_policy, real_robot) -> float: \"\"\"Test if adapted gait works on real robot. Example success rate for illustration — a real test runs the adapted gait on the robot and measures successful steps. \"\"\" return 0.78  # 78% success rate (example) def _test_obstacle_transfer(self, sim_policy, real_robot) -> float: \"\"\"Test if obstacle navigation transfers successfully. Example success rate for illustration — a real test runs the adapted policy through an obstacle course on the robot. \"\"\" return 0.82  # 82% success rate (example)"
 },
 {
  "chapter": "Week 10",
  "week": 10,
  "title": "Sim-to-Real Transfer: Bridging Simulation and Reality",
  "heading": "Quantitative Evaluation Metrics",
  "url": "/docs/week10/sim-to-real-transfer",
  "text": "from typing import Dict, List, Tuple class SimToRealEvaluator: \"\"\"Comprehensive evaluation framework for sim-to-real transfer\"\"\" def __init__(self): self.metrics_history = { 'transfer_gap': [], 'domain_similarity': [], 'task_performance': [], 'stability_metrics': [] } def compute_transfer_gap(self, sim_performance: float, real_performance: float) -> float: \"\"\"Compute the transfer gap between sim and real performance\"\"\" if sim_performance == 0: return float('inf') if real_performance != 0 else 0 # Normalized transfer gap gap = abs(sim_performance - real_performance) / abs(sim_performance) return min(gap, 10.0)  # Cap extremely large gaps def compute_domain_similarity(self, sim_features: np.ndarray, real_features: np.ndarray) -> float: \"\"\"Compute similarity between sim and real feature distributions\"\"\" from scipy.spatial.distance import wasserstein_distance"
 },
 {
  "chapter": "Week 10",
  "week": 10,
  "title": "Sim-to-Real Transfer: Bridging Simulation and Reality",
  "heading": "Quantitative Evaluation Metrics",
  "url": "/docs/week10/sim-to-real-transfer",
  "text": "sim_features: np.ndarray, real_features: np.ndarray) -> float: \"\"\"Compute similarity between sim and real feature distributions\"\"\" from scipy.spatial.distance import wasserstein_distance # Compute Wasserstein distance between distributions if sim_features.ndim > 1: # Compute distance for each feature dimension distances = [] for i in range(sim_features.shape[1]): dist = wasserstein_distance( sim_features[:, i], real_features[:, i] ) distances.append(dist) avg_distance = np.mean(distances) else: avg_distance = wasserstein_distance(sim_features, real_features) # Convert distance to similarity (higher is better) similarity = 1.0 / (1.0 + avg_distance) return similarity def compute_task_performance(self, task_results: Dict[str, float]) -> float: \"\"\"Compute overall task performance metric\"\"\" # Weight different aspects of performance weights = { 'success_rate': 0.4, 'efficiency': 0.3, 'safety': 0.2, 'smoothness': 0.1 } total_score = 0.0 for metric, weight in weights.items(): if metric in task_results: total_score += weight * task_results[metric] return total_score"
 },
 {
  "chapter": "Week 10",
  "week": 10,
  "title": "Sim-to-Real Transfer: Bridging Simulation and Reality",
  "heading": "Quantitative Evaluation Metrics",
  "url": "/docs/week10/sim-to-real-transfer",
  "text": "0.3, 'safety': 0.2, 'smoothness': 0.1 } total_score = 0.0 for metric, weight in weights.items(): if metric in task_results: total_score += weight * task_results[metric] return total_score def compute_stability_metrics(self, time_series_data: np.ndarray) -> Dict[str, float]: \"\"\"Compute stability metrics from time series data\"\"\" metrics = {} # Compute variance (lower is more stable) variance = np.var(time_series_data, axis=0) metrics['variance'] = np.mean(variance) # Compute power spectral density (for oscillation detection) if len(time_series_data) > 1: fft_data = np.fft.fft(time_series_data, axis=0) power_spectrum = np.abs(fft_data) ** 2 dominant_freq_idx = np.argmax(power_spectrum[1:], axis=0) + 1  # Skip DC component metrics['dominant_frequency'] = np.mean(dominant_freq_idx) # Compute Lyapunov exponent approximation (for chaos detection) if len(time_series_data) > 2: diff = np.diff(time_series_data, axis=0) divergence = np.mean(np.abs(diff)) metrics['divergence_rate'] = divergence return metrics def evaluate_transfer(self, sim_data: Dict, real_data: Dict) -> Dict[str, float]: \"\"\"Comprehensive evaluation of sim-to-real transfer\"\"\" results = {}"
 },
 {
  "chapter": "Week 10",
  "week": 10,
  "title": "Sim-to-Real Transfer: Bridging Simulation and Reality",
  "heading": "Quantitative Evaluation Metrics",
  "url": "/docs/week10/sim-to-real-transfer",
  "text": "= divergence return metrics def evaluate_transfer(self, sim_data: Dict, real_data: Dict) -> Dict[str, float]: \"\"\"Comprehensive evaluation of sim-to-real transfer\"\"\" results = {} # 1. Performance comparison sim_perf = sim_data.get('performance', 0.0) real_perf = real_data.get('performance', 0.0) results['transfer_gap'] = self.compute_transfer_gap(sim_perf, real_perf) # 2. Domain similarity sim_features = sim_data.get('features', np.array([])) real_features = real_data.get('features', np.array([])) if len(sim_features) > 0 and len(real_features) > 0: results['domain_similarity'] = self.compute_domain_similarity( sim_features, real_features ) # 3. Task-specific metrics sim_task_results = sim_data.get('task_results', {}) real_task_results = real_data.get('task_results', {}) results['sim_task_performance'] = self.compute_task_performance(sim_task_results) results['real_task_performance'] = self.compute_task_performance(real_task_results)"
 },
 {
  "chapter": "Week 10",
  "week": 10,
  "title": "Sim-to-Real Transfer: Bridging Simulation and Reality",
  "heading": "Quantitative Evaluation Metrics",
  "url": "/docs/week10/sim-to-real-transfer",
  "text": "real_data.get('task_results', {}) results['sim_task_performance'] = self.compute_task_performance(sim_task_results) results['real_task_performance'] = self.compute_task_performance(real_task_results) # 4. Stability analysis sim_timeseries = sim_data.get('timeseries', np.array([])) real_timeseries = real_data.get('timeseries', np.array([])) if len(real_timeseries) > 0: real_stability = self.compute_stability_metrics(real_timeseries) results.update({ f'real_{k}': v for k, v in real_stability.items() }) # 5. Overall transfer score # Combine metrics with appropriate weights gap_penalty = results['transfer_gap'] * 0.4 similarity_bonus = results.get('domain_similarity', 0) * 0.3 performance_ratio = (results['real_task_performance'] / max(results['sim_task_performance'], 0.001)) * 0.3 results['overall_transfer_score'] = max(0, 1.0 - gap_penalty + similarity_bonus + performance_ratio) # Store in history self.metrics_history['transfer_gap'].append(results['transfer_gap']) self.metrics_history['domain_similarity'].append(results.get('domain_similarity', 0)) self.metrics_history['task_performance'].append(results['real_task_performance']) return results"
 },
 {
  "chapter": "Week 10",
  "week": 10,
  "title": "Sim-to-Real Transfer: Bridging Simulation and Reality",
  "heading": "Quantitative Evaluation Metrics",
  "url": "/docs/week10/sim-to-real-transfer",
  "text": "self.metrics_history['domain_similarity'].append(results.get('domain_similarity', 0)) self.metrics_history['task_performance'].append(results['real_task_performance']) return results def plot_evaluation_results(self, results: Dict[str, float]): \"\"\"Plot evaluation results\"\"\" fig, axes = plt.subplots(2, 2, figsize=(12, 10)) # Transfer gap over time axes[0, 0].plot(self.metrics_history['transfer_gap']) axes[0, 0].set_title('Transfer Gap Over Time') axes[0, 0].set_xlabel('Evaluation #') axes[0, 0].set_ylabel('Gap') # Domain similarity over time axes[0, 1].plot(self.metrics_history['domain_similarity']) axes[0, 1].set_title('Domain Similarity Over Time') axes[0, 1].set_xlabel('Evaluation #') axes[0, 1].set_ylabel('Similarity') # Task performance over time axes[1, 0].plot(self.metrics_history['task_performance']) axes[1, 0].set_title('Task Performance Over Time') axes[1, 0].set_xlabel('Evaluation #') axes[1, 0].set_ylabel('Performance')"
 },
 {
  "chapter": "Week 10",
  "week": 10,
  "title": "Sim-to-Real Transfer: Bridging Simulation and Reality",
  "heading": "Quantitative Evaluation Metrics",
  "url": "/docs/week10/sim-to-real-transfer",
  "text": "over time axes[1, 0].plot(self.metrics_history['task_performance']) axes[1, 0].set_title('Task Performance Over Time') axes[1, 0].set_xlabel('Evaluation #') axes[1, 0].set_ylabel('Performance') # Overall scores overall_scores = [ max(0, 1.0 - gap * 0.4 + sim * 0.3 + perf * 0.3) for gap, sim, perf in zip( self.metrics_history['transfer_gap'], self.metrics_history['domain_similarity'], self.metrics_history['task_performance'] ) ] axes[1, 1].plot(overall_scores) axes[1, 1].set_title('Overall Transfer Score Over Time') axes[1, 1].set_xlabel('Evaluation #') axes[1, 1].set_ylabel('Score') plt.tight_layout() plt.show() def run_comprehensive_evaluation(): \"\"\"Run a comprehensive sim-to-real evaluation\"\"\" evaluator = SimToRealEvaluator() # Example evaluation (in practice, this would use real data) sim_data = { 'performance': 0.95, 'features': np.random.randn(100, 10),  # Simulated features 'task_results': { 'success_rate': 0.95, 'efficiency': 0.88, 'safety': 0.92, 'smoothness': 0.90 }, 'timeseries': np.random.randn(1000, 6)  # Simulated time series }"
 },
 {
  "chapter": "Week 10",
  "week": 10,
  "title": "Sim-to-Real Transfer: Bridging Simulation and Reality",
  "heading": "Quantitative Evaluation Metrics",
  "url": "/docs/week10/sim-to-real-transfer",
  "text": "10),  # Simulated features 'task_results': { 'success_rate': 0.95, 'efficiency': 0.88, 'safety': 0.92, 'smoothness': 0.90 }, 'timeseries': np.random.randn(1000, 6)  # Simulated time series } real_data = { 'performance': 0.78, 'features': np.random.randn(100, 10) * 1.2,  # Slightly different distribution 'task_results': { 'success_rate': 0.78, 'efficiency': 0.72, 'safety': 0.85, 'smoothness': 0.75 }, 'timeseries': np.random.randn(1000, 6) * 1.1  # Slightly different } results = evaluator.evaluate_transfer(sim_data, real_data) print(\"=== Sim-to-Real Transfer Evaluation Results ===\") for metric, value in results.items(): print(f\"{metric}: {value:.4f}\") return results if __name__ == \"__main__\": results = run_comprehensive_evaluation()"
 },
 {
  "chapter": "Week 10",
  "week": 10,
  "title": "Sim-to-Real Transfer: Bridging Simulation and Reality",
  "heading": "Practical Guidelines for Successful Transfer",
  "url": "/docs/week10/sim-to-real-transfer",
  "text": "class SimToRealBestPractices: \"\"\"Best practices and guidelines for successful sim-to-real transfer\"\"\" @staticmethod def get_visual_domain_randomization_guide() -> Dict[str, Any]: \"\"\"Guidelines for visual domain randomization\"\"\" return { \"minimum_requirements\": { \"texture_variability\": \"Randomize materials, colors, and lighting conditions\", \"geometric_variability\": \"Include diverse shapes and sizes of objects\", \"sensor_noise\": \"Add realistic noise, blur, and compression artifacts\", \"dynamic_elements\": \"Include moving objects and changing backgrounds\" }, \"progressive_approach\": { \"start_simple\": \"Begin with minimal randomization and gradually increase\", \"monitor_performance\": \"Track performance degradation during randomization\", \"adjust_ranges\": \"Increase randomization ranges based on model robustness\" }, \"common_pitfalls\": [ \"Over-randomization that makes sim unrealistic\", \"Under-randomization that doesn't bridge the gap\", \"Ignoring sensor-specific artifacts (e.g., rolling shutter for cameras)\" ] }"
 },
 {
  "chapter": "Week 10",
  "week": 10,
  "title": "Sim-to-Real Transfer: Bridging Simulation and Reality",
  "heading": "Practical Guidelines for Successful Transfer",
  "url": "/docs/week10/sim-to-real-transfer",
  "text": "\"common_pitfalls\": [ \"Over-randomization that makes sim unrealistic\", \"Under-randomization that doesn't bridge the gap\", \"Ignoring sensor-specific artifacts (e.g., rolling shutter for cameras)\" ] } @staticmethod def get_dynamics_calibration_guide() -> Dict[str, Any]: \"\"\"Guidelines for dynamics calibration\"\"\" return { \"identification_process\": { \"excitation_design\": \"Use persistently exciting signals that excite all modes\", \"data_quality\": \"Ensure high-frequency sampling and minimal noise\", \"validation\": \"Validate on held-out data not used for identification\" }, \"calibration_targets\": { \"mass_properties\": \"Identify mass, center of mass, and inertia tensor\", \"friction_models\": \"Characterize static, Coulomb, and viscous friction\", \"actuator_dynamics\": \"Model delays, bandwidth, and saturation effects\" }, \"iterative_refinement\": [ \"Start with basic parameters and add complexity gradually\", \"Cross-validate between simulation and reality frequently\", \"Focus on parameters that most affect task performance\" ] }"
 },
 {
  "chapter": "Week 10",
  "week": 10,
  "title": "Sim-to-Real Transfer: Bridging Simulation and Reality",
  "heading": "Practical Guidelines for Successful Transfer",
  "url": "/docs/week10/sim-to-real-transfer",
  "text": "[ \"Start with basic parameters and add complexity gradually\", \"Cross-validate between simulation and reality frequently\", \"Focus on parameters that most affect task performance\" ] } @staticmethod def get_training_strategies() -> Dict[str, Any]: \"\"\"Effective training strategies for robust policies\"\"\" return { \"domain_randomization\": { \"range_setting\": \"Set ranges based on real-world variability estimates\", \"correlation_handling\": \"Consider correlations between different parameters\", \"temporal_consistency\": \"Maintain parameter consistency within episodes\" }, \"curriculum_learning\": { \"difficulty_progression\": \"Gradually increase environment complexity\", \"skill_building\": \"Master basic skills before complex behaviors\", \"transfer_validation\": \"Validate transfer after each curriculum stage\" }, \"meta_learning\": { \"rapid_adaptation\": \"Train for quick adaptation to new environments\", \"parameter_efficient\": \"Use techniques like LoRA for efficient fine-tuning\", \"online_learning\": \"Enable continuous learning during deployment\" } }"
 },
 {
  "chapter": "Week 10",
  "week": 10,
  "title": "Sim-to-Real Transfer: Bridging Simulation and Reality",
  "heading": "Practical Guidelines for Successful Transfer",
  "url": "/docs/week10/sim-to-real-transfer",
  "text": "\"Train for quick adaptation to new environments\", \"parameter_efficient\": \"Use techniques like LoRA for efficient fine-tuning\", \"online_learning\": \"Enable continuous learning during deployment\" } } @staticmethod def get_evaluation_protocols() -> Dict[str, Any]: \"\"\"Standardized evaluation protocols\"\"\" return { \"pre_transfer_tests\": [ \"Validate simulation fidelity with system ID\", \"Test basic control capabilities in sim\", \"Establish baseline performance metrics\" ], \"transfer_validation\": [ \"Test on multiple real-world scenarios\", \"Measure performance degradation quantitatively\", \"Assess safety and stability margins\" ], \"post_transfer_refinement\": [ \"Collect real-world data for fine-tuning\", \"Update domain randomization based on findings\", \"Iterate the transfer process\" ] } def print_best_practices_summary(): \"\"\"Print a summary of best practices\"\"\" practices = SimToRealBestPractices() print(\"=== SIM-TO-REAL TRANSFER BEST PRACTICES ===\\n\") print(\"1. VISUAL DOMAIN RANDOMIZATION:\") vdr_guide = practices.get_visual_domain_randomization_guide() for req, desc in vdr_guide[\"minimum_requirements\"].items(): print(f\"   • {req.replace('_', ' ').title()}: {desc}\")"
 },
 {
  "chapter": "Week 10",
  "week": 10,
  "title": "Sim-to-Real Transfer: Bridging Simulation and Reality",
  "heading": "Practical Guidelines for Successful Transfer",
  "url": "/docs/week10/sim-to-real-transfer",
  "text": "RANDOMIZATION:\") vdr_guide = practices.get_visual_domain_randomization_guide() for req, desc in vdr_guide[\"minimum_requirements\"].items(): print(f\"   • {req.replace('_', ' ').title()}: {desc}\") print(\"\\n2. DYNAMICS CALIBRATION:\") dyn_guide = practices.get_dynamics_calibration_guide() for aspect, desc in dyn_guide[\"calibration_targets\"].items(): print(f\"   • {aspect.replace('_', ' ').title()}: {desc}\") print(\"\\n3. TRAINING STRATEGIES:\") train_guide = practices.get_training_strategies() for strategy, details in train_guide.items(): print(f\"   • {strategy.replace('_', ' ').title()}\") print(\"\\n4. EVALUATION PROTOCOLS:\") eval_protocols = practices.get_evaluation_protocols() for phase, tasks in eval_protocols.items(): print(f\"   • {phase.replace('_', ' ').title()}:\") for task in tasks: print(f\"     - {task}\") if __name__ == \"__main__\": print_best_practices_summary()"
 },
 {
  "chapter": "Week 10",
  "week": 10,
  "title": "Sim-to-Real Transfer: Bridging Simulation and Reality",
  "heading": "Hands-on Exercise",
  "url": "/docs/week10/sim-to-real-transfer",
  "text": "Create a complete sim-to-real transfer pipeline: 1. Implement domain randomization for your simulation environment 2. Collect system identification data from a real or simulated robot 3. Build a domain adaptation network 4. Train a robust policy using adversarial techniques 5. Evaluate the transfer performance quantitatively 6. Analyze the results and identify improvement areas 7. Iterate the process to improve transfer success"
 },
 {
  "chapter": "Week 10",
  "week": 10,
  "title": "Sim-to-Real Transfer: Bridging Simulation and Reality",
  "heading": "Review Questions",
  "url": "/docs/week10/sim-to-real-transfer",
  "text": "1. What is the \"reality gap\" and why is it challenging in robotics? 2. How does domain randomization help bridge the sim-to-real gap? 3. What are the key components of a successful sim-to-real transfer system? 4. How do you evaluate the success of sim-to-real transfer?"
 },
 {
  "chapter": "Week 10",
  "week": 10,
  "title": "Sim-to-Real Transfer: Bridging Simulation and Reality",
  "heading": "Check Your Understanding",
  "url": "/docs/week10/sim-to-real-transfer",
  "text": "<Quiz quizId=\"sim-to-real\" questions={ISAAC_PLATFORM_QUIZZES['sim-to-real'].questions} />"
 },
 {
  "chapter": "Week 10",
  "week": 10,
  "title": "Sim-to-Real Transfer: Bridging Simulation and Reality",
  "heading": "Further Reading",
  "url": "/docs/week10/sim-to-real-transfer",
  "text": "- \"Sim-to-Real Transfer in Deep Reinforcement Learning for Robotics\" by James et al. - \"Domain Randomization for Transferring Deep Neural Networks\" by Tobin et al. - \"Generalizing Skills with Semi-Supervised Reinforcement Learning\" by Finn et al. - \"Learning Agile Robotic Locomotion Skills by Imitating Animals\" by Peng et al."
 },
 {
  "chapter": "Week 11",
  "week": 11,
  "title": "Humanoid Robot Kinematics",
  "heading": "",
  "url": "/docs/week11/humanoid-kinematics",
  "text": "This chapter covers the mathematical foundations of humanoid robot kinematics, including forward and inverse kinematics, balance control, and bipedal locomotion principles essential for physical AI applications."
 },
 {
  "chapter": "Week 11",
  "week": 11,
  "title": "Humanoid Robot Kinematics",
  "heading": "Learning Objectives",
  "url": "/docs/week11/humanoid-kinematics",
  "text": "By the end of this week, you will be able to: - Understand humanoid robot kinematic structures and joint configurations - Implement forward and inverse kinematics for humanoid robots - Design balance control algorithms for bipedal locomotion - Apply kinematic constraints for humanoid movement - Integrate kinematic models with perception and control systems"
 },
 {
  "chapter": "Week 11",
  "week": 11,
  "title": "Humanoid Robot Kinematics",
  "heading": "Prerequisites",
  "url": "/docs/week11/humanoid-kinematics",
  "text": "- Understanding of ROS 2 concepts (Weeks 3-5) - Basic knowledge of linear algebra and transformation matrices - Understanding of Isaac Sim (Weeks 8-10) - Familiarity with sensor fusion (Week 11)"
 },
 {
  "chapter": "Week 11",
  "week": 11,
  "title": "Humanoid Robot Kinematics",
  "heading": "Introduction to Humanoid Kinematics",
  "url": "/docs/week11/humanoid-kinematics",
  "text": "Humanoid robots have anthropomorphic structures designed to operate in human environments. Their kinematic chains are complex, involving: - Multiple limbs (legs, arms, head) - Bipedal locomotion requirements - Balance and stability considerations - Manipulation capabilities with dexterous hands"
 },
 {
  "chapter": "Week 11",
  "week": 11,
  "title": "Humanoid Robot Kinematics",
  "heading": "Key Kinematic Challenges",
  "url": "/docs/week11/humanoid-kinematics",
  "text": "1. **Degrees of Freedom**: Managing complex joint configurations 2. **Balance Control**: Maintaining stability during locomotion 3. **Collision Avoidance**: Ensuring self-collision prevention 4. **Workspace Optimization**: Maximizing operational workspace 5. **Smooth Transitions**: Ensuring stable gait transitions"
 },
 {
  "chapter": "Week 11",
  "week": 11,
  "title": "Humanoid Robot Kinematics",
  "heading": "Forward Kinematics for Humanoid Robots",
  "url": "/docs/week11/humanoid-kinematics",
  "text": "Forward kinematics computes the end-effector position given joint angles: from typing import List, Dict, Tuple class HumanoidKinematics: \"\"\"Humanoid robot kinematics calculator\"\"\" def __init__(self): # Define humanoid joint structure self.joint_names = [ # Torso 'torso_pitch', 'torso_roll', 'torso_yaw', # Left leg 'left_hip_yaw', 'left_hip_roll', 'left_hip_pitch', 'left_knee', 'left_ankle_pitch', 'left_ankle_roll', # Right leg 'right_hip_yaw', 'right_hip_roll', 'right_hip_pitch', 'right_knee', 'right_ankle_pitch', 'right_ankle_roll', # Left arm 'left_shoulder_pitch', 'left_shoulder_roll', 'left_shoulder_yaw', 'left_elbow', 'left_wrist_pitch', 'left_wrist_yaw', # Right arm 'right_shoulder_pitch', 'right_shoulder_roll', 'right_shoulder_yaw', 'right_elbow', 'right_wrist_pitch', 'right_wrist_yaw', # Head 'neck_yaw', 'neck_pitch' ] # Joint limits (in radians) self.joint_limits = self.define_joint_limits() # Link lengths and offsets self.link_parameters = self.define_link_parameters()"
 },
 {
  "chapter": "Week 11",
  "week": 11,
  "title": "Humanoid Robot Kinematics",
  "heading": "Forward Kinematics for Humanoid Robots",
  "url": "/docs/week11/humanoid-kinematics",
  "text": "# Head 'neck_yaw', 'neck_pitch' ] # Joint limits (in radians) self.joint_limits = self.define_joint_limits() # Link lengths and offsets self.link_parameters = self.define_link_parameters() def define_joint_limits(self) -> Dict[str, Tuple[float, float]]: \"\"\"Define joint limits for humanoid robot\"\"\" return { 'torso_pitch': (-0.5, 0.5), 'torso_roll': (-0.3, 0.3), 'torso_yaw': (-0.5, 0.5), 'left_hip_yaw': (-0.4, 0.4), 'left_hip_roll': (-0.5, 0.5), 'left_hip_pitch': (-1.5, 0.5), 'left_knee': (0.0, 2.5), 'left_ankle_pitch': (-0.5, 0.5), 'left_ankle_roll': (-0.3, 0.3), 'right_hip_yaw': (-0.4, 0.4), 'right_hip_roll': (-0.5, 0.5), 'right_hip_pitch': (-1.5, 0.5), 'right_knee': (0.0, 2.5), 'right_ankle_pitch': (-0.5, 0.5), 'right_ankle_roll': (-0.3, 0.3), 'left_shoulder_pitch': (-2.0, 2.0), 'left_shoulder_roll': (-0.5, 1.5), 'left_shoulder_yaw': (-2.0, 1.0), 'left_elbow': (-2.0, 0.0), 'left_wrist_pitch': (-1.0, 1.0), 'left_wrist_yaw': (-1.0, 1.0), 'right_shoulder_pitch': (-2.0, 2.0), 'right_shoulder_roll': (-1.5, 0.5), 'right_shoulder_yaw': (-1.0, 2.0), 'right_elbow': (0.0, 2.0), 'right_wrist_pitch': (-1.0, 1.0), 'right_wrist_yaw': (-1.0, 1.0), 'neck_yaw': (-0.5, 0.5), 'neck_pitch': (-0.5, 0.5) }"
 },
 {
  "chapter": "Week 11",
  "week": 11,
  "title": "Humanoid Robot Kinematics",
  "heading": "Forward Kinematics for Humanoid Robots",
  "url": "/docs/week11/humanoid-kinematics",
  "text": "(-1.5, 0.5), 'right_shoulder_yaw': (-1.0, 2.0), 'right_elbow': (0.0, 2.0), 'right_wrist_pitch': (-1.0, 1.0), 'right_wrist_yaw': (-1.0, 1.0), 'neck_yaw': (-0.5, 0.5), 'neck_pitch': (-0.5, 0.5) } def define_link_parameters(self) -> Dict[str, Dict]: \"\"\"Define DH parameters and link properties for humanoid\"\"\" return { # Torso links 'torso': { 'length': 0.5,  # torso height 'offset': [0, 0, 0.5]  # from pelvis }, # Leg links 'upper_leg': { 'length': 0.4,  # thigh length 'offset': [0, 0, -0.4]  # from hip }, 'lower_leg': { 'length': 0.4,  # shin length 'offset': [0, 0, -0.4]  # from knee }, 'foot': { 'length': 0.25,  # foot length 'offset': [0.1, 0, -0.1]  # from ankle }, # Arm links 'upper_arm': { 'length': 0.3,  # upper arm length 'offset': [0.15, 0, 0.1]  # from shoulder }, 'lower_arm': { 'length': 0.3,  # forearm length 'offset': [0.3, 0, 0]  # from elbow }, 'hand': { 'length': 0.15,  # hand length 'offset': [0.15, 0, 0]  # from wrist } } def dh_transform(self, theta: float, d: float, a: float, alpha: float) -> np.ndarray: \"\"\"Compute Denavit-Hartenberg transformation matrix\"\"\" ct, st = math.cos(theta), math.sin(theta) ca, sa = math.cos(alpha), math.sin(alpha)"
 },
 {
  "chapter": "Week 11",
  "week": 11,
  "title": "Humanoid Robot Kinematics",
  "heading": "Forward Kinematics for Humanoid Robots",
  "url": "/docs/week11/humanoid-kinematics",
  "text": "float, d: float, a: float, alpha: float) -> np.ndarray: \"\"\"Compute Denavit-Hartenberg transformation matrix\"\"\" ct, st = math.cos(theta), math.sin(theta) ca, sa = math.cos(alpha), math.sin(alpha) T = np.array([ [ct, -st * ca, st * sa, a * ct], [st, ct * ca, -ct * sa, a * st], [0, sa, ca, d], [0, 0, 0, 1] ]) return T def forward_kinematics_leg(self, joint_angles: List[float], leg_side: str) -> Dict[str, np.ndarray]: \"\"\"Compute forward kinematics for a single leg\"\"\" if leg_side not in ['left', 'right']: raise ValueError(\"Leg side must be 'left' or 'right'\") # Extract joint angles for this leg if leg_side == 'left': hip_yaw, hip_roll, hip_pitch, knee, ankle_pitch, ankle_roll = joint_angles else:  # right hip_yaw, hip_roll, hip_pitch, knee, ankle_pitch, ankle_roll = joint_angles # Define DH parameters for leg (simplified model) # Hip (3 DOF) -> Knee -> Ankle (2 DOF) transforms = [] # Hip yaw joint T_hip_yaw = self.dh_transform(hip_yaw, 0, 0, 0) transforms.append(T_hip_yaw) # Hip roll joint T_hip_roll = self.dh_transform(hip_roll, 0, 0, math.pi/2) transforms.append(T_hip_yaw @ T_hip_roll)"
 },
 {
  "chapter": "Week 11",
  "week": 11,
  "title": "Humanoid Robot Kinematics",
  "heading": "Forward Kinematics for Humanoid Robots",
  "url": "/docs/week11/humanoid-kinematics",
  "text": "joint T_hip_yaw = self.dh_transform(hip_yaw, 0, 0, 0) transforms.append(T_hip_yaw) # Hip roll joint T_hip_roll = self.dh_transform(hip_roll, 0, 0, math.pi/2) transforms.append(T_hip_yaw @ T_hip_roll) # Hip pitch joint T_hip_pitch = self.dh_transform(hip_pitch, 0, 0, -math.pi/2) transforms.append(transforms[1] @ T_hip_pitch) # Upper leg (thigh) T_upper_leg = self.dh_transform(0, -0.4, 0, 0)  # 40cm thigh transforms.append(transforms[2] @ T_upper_leg) # Knee joint T_knee = self.dh_transform(knee, 0, 0, 0) transforms.append(transforms[3] @ T_knee) # Lower leg (shin) T_lower_leg = self.dh_transform(0, -0.4, 0, 0)  # 40cm shin transforms.append(transforms[4] @ T_lower_leg) # Ankle pitch joint T_ankle_pitch = self.dh_transform(ankle_pitch, 0, 0, 0) transforms.append(transforms[5] @ T_ankle_pitch) # Ankle roll joint T_ankle_roll = self.dh_transform(0, 0, 0, math.pi/2) transforms.append(transforms[6] @ T_ankle_roll) # Foot T_foot = self.dh_transform(0, -0.05, 0, 0)  # 5cm foot offset transforms.append(transforms[7] @ T_foot)"
 },
 {
  "chapter": "Week 11",
  "week": 11,
  "title": "Humanoid Robot Kinematics",
  "heading": "Forward Kinematics for Humanoid Robots",
  "url": "/docs/week11/humanoid-kinematics",
  "text": "= self.dh_transform(0, 0, 0, math.pi/2) transforms.append(transforms[6] @ T_ankle_roll) # Foot T_foot = self.dh_transform(0, -0.05, 0, 0)  # 5cm foot offset transforms.append(transforms[7] @ T_foot) return { 'hip': transforms[2],  # After 3 DOF hip joints 'knee': transforms[5],  # After knee joint 'ankle': transforms[7],  # After ankle joints 'foot': transforms[8]   # Final foot position } def forward_kinematics_arm(self, joint_angles: List[float], arm_side: str) -> Dict[str, np.ndarray]: \"\"\"Compute forward kinematics for a single arm\"\"\" if arm_side not in ['left', 'right']: raise ValueError(\"Arm side must be 'left' or 'right'\") # Extract joint angles for this arm if arm_side == 'left': shoulder_pitch, shoulder_roll, shoulder_yaw, elbow, wrist_pitch, wrist_yaw = joint_angles else:  # right shoulder_pitch, shoulder_roll, shoulder_yaw, elbow, wrist_pitch, wrist_yaw = joint_angles # Define DH parameters for arm transforms = [] # Shoulder pitch T_shoulder_pitch = self.dh_transform(shoulder_pitch, 0, 0, 0) transforms.append(T_shoulder_pitch) # Shoulder roll T_shoulder_roll = self.dh_transform(shoulder_roll, 0, 0, math.pi/2) transforms.append(transforms[0] @ T_shoulder_roll)"
 },
 {
  "chapter": "Week 11",
  "week": 11,
  "title": "Humanoid Robot Kinematics",
  "heading": "Forward Kinematics for Humanoid Robots",
  "url": "/docs/week11/humanoid-kinematics",
  "text": "0, 0, 0) transforms.append(T_shoulder_pitch) # Shoulder roll T_shoulder_roll = self.dh_transform(shoulder_roll, 0, 0, math.pi/2) transforms.append(transforms[0] @ T_shoulder_roll) # Shoulder yaw T_shoulder_yaw = self.dh_transform(shoulder_yaw, 0, 0, -math.pi/2) transforms.append(transforms[1] @ T_shoulder_yaw) # Upper arm T_upper_arm = self.dh_transform(0, -0.3, 0, 0)  # 30cm upper arm transforms.append(transforms[2] @ T_upper_arm) # Elbow joint T_elbow = self.dh_transform(elbow, 0, 0, 0) transforms.append(transforms[3] @ T_elbow) # Lower arm T_lower_arm = self.dh_transform(0, -0.3, 0, 0)  # 30cm forearm transforms.append(transforms[4] @ T_lower_arm) # Wrist pitch T_wrist_pitch = self.dh_transform(wrist_pitch, 0, 0, 0) transforms.append(transforms[5] @ T_wrist_pitch) # Wrist yaw T_wrist_yaw = self.dh_transform(wrist_yaw, 0, 0, 0) transforms.append(transforms[6] @ T_wrist_yaw) # Hand T_hand = self.dh_transform(0, -0.15, 0, 0)  # 15cm hand transforms.append(transforms[7] @ T_hand)"
 },
 {
  "chapter": "Week 11",
  "week": 11,
  "title": "Humanoid Robot Kinematics",
  "heading": "Forward Kinematics for Humanoid Robots",
  "url": "/docs/week11/humanoid-kinematics",
  "text": "= self.dh_transform(wrist_yaw, 0, 0, 0) transforms.append(transforms[6] @ T_wrist_yaw) # Hand T_hand = self.dh_transform(0, -0.15, 0, 0)  # 15cm hand transforms.append(transforms[7] @ T_hand) return { 'shoulder': transforms[2],  # After 3 DOF shoulder joints 'elbow': transforms[4],     # After elbow joint 'wrist': transforms[6],     # After wrist joints 'hand': transforms[7]       # Final hand position } def compute_full_humanoid_fk(self, joint_angles: Dict[str, List[float]]) -> Dict[str, Dict[str, np.ndarray]]: \"\"\"Compute full forward kinematics for humanoid robot\"\"\" result = {} # Compute leg FK if 'left_leg' in joint_angles: result['left_leg'] = self.forward_kinematics_leg(joint_angles['left_leg'], 'left') if 'right_leg' in joint_angles: result['right_leg'] = self.forward_kinematics_leg(joint_angles['right_leg'], 'right') # Compute arm FK if 'left_arm' in joint_angles: result['left_arm'] = self.forward_kinematics_arm(joint_angles['left_arm'], 'left') if 'right_arm' in joint_angles: result['right_arm'] = self.forward_kinematics_arm(joint_angles['right_arm'], 'right')"
 },
 {
  "chapter": "Week 11",
  "week": 11,
  "title": "Humanoid Robot Kinematics",
  "heading": "Forward Kinematics for Humanoid Robots",
  "url": "/docs/week11/humanoid-kinematics",
  "text": "= self.forward_kinematics_arm(joint_angles['left_arm'], 'left') if 'right_arm' in joint_angles: result['right_arm'] = self.forward_kinematics_arm(joint_angles['right_arm'], 'right') # Compute head FK if 'head' in joint_angles: neck_yaw, neck_pitch = joint_angles['head'] T_neck_yaw = self.dh_transform(neck_yaw, 0, 0, 0) T_neck_pitch = self.dh_transform(neck_pitch, 0, 0, math.pi/2) T_head = T_neck_yaw @ T_neck_pitch result['head'] = {'position': T_head} return result def get_end_effector_position(self, transform_matrix: np.ndarray) -> np.ndarray: \"\"\"Extract end-effector position from transformation matrix\"\"\" return transform_matrix[:3, 3]"
 },
 {
  "chapter": "Week 11",
  "week": 11,
  "title": "Humanoid Robot Kinematics",
  "heading": "Inverse Kinematics for Humanoid Control",
  "url": "/docs/week11/humanoid-kinematics",
  "text": "class HumanoidInverseKinematics: \"\"\"Inverse kinematics solver for humanoid robots\"\"\" def __init__(self, kinematics_model: HumanoidKinematics): self.kinematics = kinematics_model def compute_inverse_kinematics_leg(self, target_position: np.ndarray, target_orientation: np.ndarray, leg_side: str, current_angles: List[float] = None) -> List[float]: \"\"\"Compute inverse kinematics for leg to reach target position\"\"\" # Use Jacobian-based iterative method for IK if current_angles is None: current_angles = [0.0] * 6  # Default joint angles # Target pose as 4x4 transformation matrix target_pose = np.eye(4) target_pose[:3, 3] = target_position target_pose[:3, :3] = self.quaternion_to_rotation_matrix(target_orientation) # Iterative IK solution max_iterations = 100 tolerance = 0.001 for i in range(max_iterations): # Compute current end-effector pose joint_angles_dict = { 'left_leg' if leg_side == 'left' else 'right_leg': current_angles } fk_result = self.kinematics.compute_full_humanoid_fk(joint_angles_dict) current_pose = fk_result[f'{leg_side}_leg']['foot']"
 },
 {
  "chapter": "Week 11",
  "week": 11,
  "title": "Humanoid Robot Kinematics",
  "heading": "Inverse Kinematics for Humanoid Control",
  "url": "/docs/week11/humanoid-kinematics",
  "text": "= { 'left_leg' if leg_side == 'left' else 'right_leg': current_angles } fk_result = self.kinematics.compute_full_humanoid_fk(joint_angles_dict) current_pose = fk_result[f'{leg_side}_leg']['foot'] # Calculate error position_error = target_position - self.kinematics.get_end_effector_position(current_pose) orientation_error = self.calculate_orientation_error( current_pose[:3, :3], target_pose[:3, :3] ) total_error = np.concatenate([position_error, orientation_error]) if np.linalg.norm(total_error) < tolerance: break  # Solution found # Compute Jacobian jacobian = self.compute_jacobian_leg(current_angles, leg_side) # Compute joint angle update if jacobian.shape[0] == jacobian.shape[1]: # Square Jacobian - use direct inverse joint_delta = np.linalg.inv(jacobian) @ total_error else: # Non-square Jacobian - use pseudoinverse joint_delta = np.linalg.pinv(jacobian) @ total_error # Update joint angles current_angles = [a + da for a, da in zip(current_angles, joint_delta)] # Apply joint limits current_angles = self.apply_joint_limits(current_angles, leg_side) return current_angles"
 },
 {
  "chapter": "Week 11",
  "week": 11,
  "title": "Humanoid Robot Kinematics",
  "heading": "Inverse Kinematics for Humanoid Control",
  "url": "/docs/week11/humanoid-kinematics",
  "text": "joint angles current_angles = [a + da for a, da in zip(current_angles, joint_delta)] # Apply joint limits current_angles = self.apply_joint_limits(current_angles, leg_side) return current_angles def compute_inverse_kinematics_arm(self, target_position: np.ndarray, target_orientation: np.ndarray, arm_side: str, current_angles: List[float] = None) -> List[float]: \"\"\"Compute inverse kinematics for arm to reach target position\"\"\" if current_angles is None: current_angles = [0.0] * 6  # Default joint angles # Target pose as 4x4 transformation matrix target_pose = np.eye(4) target_pose[:3, 3] = target_position target_pose[:3, :3] = self.quaternion_to_rotation_matrix(target_orientation) # Iterative IK solution max_iterations = 100 tolerance = 0.001 for i in range(max_iterations): # Compute current end-effector pose joint_angles_dict = { 'left_arm' if arm_side == 'left' else 'right_arm': current_angles } fk_result = self.kinematics.compute_full_humanoid_fk(joint_angles_dict) current_pose = fk_result[f'{arm_side}_arm']['hand']"
 },
 {
  "chapter": "Week 11",
  "week": 11,
  "title": "Humanoid Robot Kinematics",
  "heading": "Inverse Kinematics for Humanoid Control",
  "url": "/docs/week11/humanoid-kinematics",
  "text": "= { 'left_arm' if arm_side == 'left' else 'right_arm': current_angles } fk_result = self.kinematics.compute_full_humanoid_fk(joint_angles_dict) current_pose = fk_result[f'{arm_side}_arm']['hand'] # Calculate error position_error = target_position - self.kinematics.get_end_effector_position(current_pose) orientation_error = self.calculate_orientation_error( current_pose[:3, :3], target_pose[:3, :3] ) total_error = np.concatenate([position_error, orientation_error]) if np.linalg.norm(total_error) < tolerance: break  # Solution found # Compute Jacobian jacobian = self.compute_jacobian_arm(current_angles, arm_side) # Compute joint angle update if jacobian.shape[0] == jacobian.shape[1]: # Square Jacobian - use direct inverse joint_delta = np.linalg.inv(jacobian) @ total_error else: # Non-square Jacobian - use pseudoinverse joint_delta = np.linalg.pinv(jacobian) @ total_error # Update joint angles current_angles = [a + da for a, da in zip(current_angles, joint_delta)] # Apply joint limits current_angles = self.apply_joint_limits_arm(current_angles, arm_side) return current_angles"
 },
 {
  "chapter": "Week 11",
  "week": 11,
  "title": "Humanoid Robot Kinematics",
  "heading": "Inverse Kinematics for Humanoid Control",
  "url": "/docs/week11/humanoid-kinematics",
  "text": "joint angles current_angles = [a + da for a, da in zip(current_angles, joint_delta)] # Apply joint limits current_angles = self.apply_joint_limits_arm(current_angles, arm_side) return current_angles def compute_jacobian_leg(self, joint_angles: List[float], leg_side: str) -> np.ndarray: \"\"\"Compute the 6x6 Jacobian for the leg (foot linear + angular velocity vs joint velocities) by central finite differences of the forward kinematics above. Accurate enough for the IK examples in this chapter; an analytic Jacobian is faster for real-time use.\"\"\" eps = 1e-6 angles = np.asarray(joint_angles, dtype=float) jacobian = np.zeros((6, 6)) for i in range(6): plus = angles.copy() plus[i] += eps minus = angles.copy() minus[i] -= eps pose_plus = self.forward_kinematics_leg(plus.tolist(), leg_side)['foot'] pose_minus = self.forward_kinematics_leg(minus.tolist(), leg_side)['foot'] # Linear part: change in foot position jacobian[:3, i] = (pose_plus[:3, 3] - pose_minus[:3, 3]) / (2 * eps) # Angular part: change in foot orientation, as a rotation vector angle, axis = self.rotation_matrix_to_axis_angle( pose_plus[:3, :3] @ pose_minus[:3, :3].T ) jacobian[3:, i] = axis * angle / (2 * eps) return jacobian"
 },
 {
  "chapter": "Week 11",
  "week": 11,
  "title": "Humanoid Robot Kinematics",
  "heading": "Inverse Kinematics for Humanoid Control",
  "url": "/docs/week11/humanoid-kinematics",
  "text": "in foot orientation, as a rotation vector angle, axis = self.rotation_matrix_to_axis_angle( pose_plus[:3, :3] @ pose_minus[:3, :3].T ) jacobian[3:, i] = axis * angle / (2 * eps) return jacobian def compute_jacobian_arm(self, joint_angles: List[float], arm_side: str) -> np.ndarray: \"\"\"Compute the 6x6 Jacobian for the arm (hand linear + angular velocity vs joint velocities) by central finite differences of the forward kinematics above.\"\"\" eps = 1e-6 angles = np.asarray(joint_angles, dtype=float) jacobian = np.zeros((6, 6)) for i in range(6): plus = angles.copy() plus[i] += eps minus = angles.copy() minus[i] -= eps pose_plus = self.forward_kinematics_arm(plus.tolist(), arm_side)['hand'] pose_minus = self.forward_kinematics_arm(minus.tolist(), arm_side)['hand'] # Linear part: change in hand position jacobian[:3, i] = (pose_plus[:3, 3] - pose_minus[:3, 3]) / (2 * eps) # Angular part: change in hand orientation, as a rotation vector angle, axis = self.rotation_matrix_to_axis_angle( pose_plus[:3, :3] @ pose_minus[:3, :3].T ) jacobian[3:, i] = axis * angle / (2 * eps) return jacobian"
 },
 {
  "chapter": "Week 11",
  "week": 11,
  "title": "Humanoid Robot Kinematics",
  "heading": "Inverse Kinematics for Humanoid Control",
  "url": "/docs/week11/humanoid-kinematics",
  "text": "in hand orientation, as a rotation vector angle, axis = self.rotation_matrix_to_axis_angle( pose_plus[:3, :3] @ pose_minus[:3, :3].T ) jacobian[3:, i] = axis * angle / (2 * eps) return jacobian def quaternion_to_rotation_matrix(self, quaternion: np.ndarray) -> np.ndarray: \"\"\"Convert quaternion to rotation matrix\"\"\" qw, qx, qy, qz = quaternion # Convert to rotation matrix R = np.array([ [1 - 2*(qy**2 + qz**2), 2*(qx*qy - qw*qz), 2*(qx*qz + qw*qy)], [2*(qx*qy + qw*qz), 1 - 2*(qx**2 + qz**2), 2*(qy*qz - qw*qx)], [2*(qx*qz - qw*qy), 2*(qy*qz + qw*qx), 1 - 2*(qx**2 + qy**2)] ]) return R def calculate_orientation_error(self, current_R: np.ndarray, target_R: np.ndarray) -> np.ndarray: \"\"\"Calculate orientation error between two rotation matrices\"\"\" # Compute relative rotation R_rel = target_R @ current_R.T # Convert to axis-angle representation angle, axis = self.rotation_matrix_to_axis_angle(R_rel) # Return orientation error as axis-angle scaled by angle return axis * angle def rotation_matrix_to_axis_angle(self, R: np.ndarray) -> Tuple[float, np.ndarray]: \"\"\"Convert rotation matrix to axis-angle representation\"\"\" angle = math.acos(max(-1, min(1, (np.trace(R) - 1) / 2)))"
 },
 {
  "chapter": "Week 11",
  "week": 11,
  "title": "Humanoid Robot Kinematics",
  "heading": "Inverse Kinematics for Humanoid Control",
  "url": "/docs/week11/humanoid-kinematics",
  "text": "rotation_matrix_to_axis_angle(self, R: np.ndarray) -> Tuple[float, np.ndarray]: \"\"\"Convert rotation matrix to axis-angle representation\"\"\" angle = math.acos(max(-1, min(1, (np.trace(R) - 1) / 2))) if abs(angle) < 1e-6:  # Very small rotation return 0.0, np.array([0, 0, 1])  # Return arbitrary axis axis = np.array([ R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1] ]) / (2 * math.sin(angle)) axis = axis / np.linalg.norm(axis)  # Normalize axis return angle, axis def apply_joint_limits(self, angles: List[float], leg_side: str) -> List[float]: \"\"\"Apply joint limits to prevent damage\"\"\" limited_angles = [] # Get appropriate joint limits if leg_side == 'left': joint_names = ['left_hip_yaw', 'left_hip_roll', 'left_hip_pitch', 'left_knee', 'left_ankle_pitch', 'left_ankle_roll'] else: joint_names = ['right_hip_yaw', 'right_hip_roll', 'right_hip_pitch', 'right_knee', 'right_ankle_pitch', 'right_ankle_roll'] for i, angle in enumerate(angles): joint_name = joint_names[i] min_limit, max_limit = self.kinematics.joint_limits[joint_name] limited_angle = max(min_limit, min(max_limit, angle)) limited_angles.append(limited_angle) return limited_angles"
 },
 {
  "chapter": "Week 11",
  "week": 11,
  "title": "Humanoid Robot Kinematics",
  "heading": "Inverse Kinematics for Humanoid Control",
  "url": "/docs/week11/humanoid-kinematics",
  "text": "= joint_names[i] min_limit, max_limit = self.kinematics.joint_limits[joint_name] limited_angle = max(min_limit, min(max_limit, angle)) limited_angles.append(limited_angle) return limited_angles def apply_joint_limits_arm(self, angles: List[float], arm_side: str) -> List[float]: \"\"\"Apply joint limits to arm joints\"\"\" limited_angles = [] # Get appropriate joint limits if arm_side == 'left': joint_names = ['left_shoulder_pitch', 'left_shoulder_roll', 'left_shoulder_yaw', 'left_elbow', 'left_wrist_pitch', 'left_wrist_yaw'] else: joint_names = ['right_shoulder_pitch', 'right_shoulder_roll', 'right_shoulder_yaw', 'right_elbow', 'right_wrist_pitch', 'right_wrist_yaw'] for i, angle in enumerate(angles): joint_name = joint_names[i] min_limit, max_limit = self.kinematics.joint_limits[joint_name] limited_angle = max(min_limit, min(max_limit, angle)) limited_angles.append(limited_angle) return limited_angles"
 },
 {
  "chapter": "Week 11",
  "week": 11,
  "title": "Humanoid Robot Kinematics",
  "heading": "Center of Mass and Zero Moment Point Control",
  "url": "/docs/week11/humanoid-kinematics",
  "text": "class BalanceController: \"\"\"Balance controller for humanoid robots\"\"\" def __init__(self): # Robot physical parameters self.com_height = 0.85  # Center of mass height (meters) self.foot_separation = 0.2  # Lateral foot separation (meters) self.gravity = 9.81 # Balance control gains self.com_x_gain = 10.0 self.com_y_gain = 10.0 self.com_z_gain = 5.0 self.omega_gain = 50.0  # Angular velocity feedback # Support polygon parameters self.support_polygon = self.calculate_support_polygon() # Balance state self.com_position = np.array([0.0, 0.0, self.com_height]) self.com_velocity = np.array([0.0, 0.0, 0.0]) self.com_acceleration = np.array([0.0, 0.0, 0.0]) def calculate_support_polygon(self) -> Dict: \"\"\"Calculate current support polygon based on foot positions\"\"\" # Define support polygon as convex hull of feet contact points # For bipedal: rectangle around both feet return { 'left_front': np.array([0.15, self.foot_separation/2, 0]), 'left_back': np.array([-0.15, self.foot_separation/2, 0]), 'right_front': np.array([0.15, -self.foot_separation/2, 0]), 'right_back': np.array([-0.15, -self.foot_separation/2, 0]), 'center': np.array([0, 0, 0]) }"
 },
 {
  "chapter": "Week 11",
  "week": 11,
  "title": "Humanoid Robot Kinematics",
  "heading": "Center of Mass and Zero Moment Point Control",
  "url": "/docs/week11/humanoid-kinematics",
  "text": "np.array([-0.15, self.foot_separation/2, 0]), 'right_front': np.array([0.15, -self.foot_separation/2, 0]), 'right_back': np.array([-0.15, -self.foot_separation/2, 0]), 'center': np.array([0, 0, 0]) } def compute_balance_control(self, robot_state: Dict) -> Dict: \"\"\"Compute balance control commands based on current state\"\"\" # Get current CoM position and velocity current_com = robot_state.get('com_position', self.com_position) current_com_vel = robot_state.get('com_velocity', self.com_velocity) # Calculate Zero Moment Point (ZMP) zmp = self.calculate_zmp(current_com, current_com_vel) # Calculate desired ZMP based on support polygon desired_zmp = self.calculate_desired_zmp(robot_state) # Calculate ZMP error zmp_error = desired_zmp - zmp[:2]  # Only x, y components # Calculate CoM tracking error com_error = desired_zmp - current_com[:2] # Balance control commands balance_commands = { 'com_x_correction': self.com_x_gain * com_error[0], 'com_y_correction': self.com_y_gain * com_error[1], 'zmp_x_correction': self.com_x_gain * zmp_error[0], 'zmp_y_correction': self.com_y_gain * zmp_error[1], 'angular_velocity_feedback': self.omega_gain * current_com_vel[2]  # z component }"
 },
 {
  "chapter": "Week 11",
  "week": 11,
  "title": "Humanoid Robot Kinematics",
  "heading": "Center of Mass and Zero Moment Point Control",
  "url": "/docs/week11/humanoid-kinematics",
  "text": "'zmp_x_correction': self.com_x_gain * zmp_error[0], 'zmp_y_correction': self.com_y_gain * zmp_error[1], 'angular_velocity_feedback': self.omega_gain * current_com_vel[2]  # z component } # Calculate stability metrics stability_metrics = self.calculate_stability_metrics(zmp, current_com) return { 'balance_commands': balance_commands, 'stability_metrics': stability_metrics, 'desired_zmp': desired_zmp, 'current_zmp': zmp[:2] } def calculate_zmp(self, com_pos: np.ndarray, com_vel: np.ndarray) -> np.ndarray: \"\"\"Calculate Zero Moment Point from CoM state\"\"\" # ZMP = CoM_xy - (CoM_z / g) * CoM_acc_xy # In steady state: ZMP ≈ CoM_xy (assuming no acceleration) # For dynamic state: incorporate velocity and acceleration terms # Simplified ZMP calculation zmp_x = com_pos[0] - (com_pos[2] / self.gravity) * com_vel[0] zmp_y = com_pos[1] - (com_pos[2] / self.gravity) * com_vel[1] return np.array([zmp_x, zmp_y, 0.0]) def calculate_desired_zmp(self, robot_state: Dict) -> np.ndarray: \"\"\"Calculate desired ZMP based on gait phase and foot positions\"\"\" # For walking, desired ZMP follows a trajectory between feet # For standing, desired ZMP is at support polygon center"
 },
 {
  "chapter": "Week 11",
  "week": 11,
  "title": "Humanoid Robot Kinematics",
  "heading": "Center of Mass and Zero Moment Point Control",
  "url": "/docs/week11/humanoid-kinematics",
  "text": "-> np.ndarray: \"\"\"Calculate desired ZMP based on gait phase and foot positions\"\"\" # For walking, desired ZMP follows a trajectory between feet # For standing, desired ZMP is at support polygon center left_foot_pos = robot_state.get('left_foot_position', np.array([0.0, 0.1, 0.0])) right_foot_pos = robot_state.get('right_foot_position', np.array([0.0, -0.1, 0.0])) # Calculate midpoint between feet center_of_support = (left_foot_pos + right_foot_pos) / 2.0 # For simple standing, target center of support polygon # In gait, this would follow the gait pattern return center_of_support[:2]  # x, y only def calculate_stability_metrics(self, zmp: np.ndarray, com_pos: np.ndarray) -> Dict: \"\"\"Calculate various stability metrics\"\"\" # Calculate distance from ZMP to support polygon edge zmp_x, zmp_y = zmp[0], zmp[1]"
 },
 {
  "chapter": "Week 11",
  "week": 11,
  "title": "Humanoid Robot Kinematics",
  "heading": "Center of Mass and Zero Moment Point Control",
  "url": "/docs/week11/humanoid-kinematics",
  "text": "zmp: np.ndarray, com_pos: np.ndarray) -> Dict: \"\"\"Calculate various stability metrics\"\"\" # Calculate distance from ZMP to support polygon edge zmp_x, zmp_y = zmp[0], zmp[1] # Get support polygon boundaries poly = self.support_polygon min_x = min([p[0] for p in [poly['left_front'], poly['left_back'], poly['right_front'], poly['right_back']]]) max_x = max([p[0] for p in [poly['left_front'], poly['left_back'], poly['right_front'], poly['right_back']]]) min_y = min([p[1] for p in [poly['left_front'], poly['left_back'], poly['right_front'], poly['right_back']]]) max_y = max([p[1] for p in [poly['left_front'], poly['left_back'], poly['right_front'], poly['right_back']]]) # Calculate margins to edges margin_x = min(zmp_x - min_x, max_x - zmp_x) margin_y = min(zmp_y - min_y, max_y - zmp_y) margin_min = min(margin_x, margin_y) # Calculate distance from CoM to ZMP com_zmp_distance = np.linalg.norm(com_pos[:2] - zmp[:2]) return { 'zmp_margin': margin_min, 'com_zmp_distance': com_zmp_distance, 'is_stable': margin_min > 0.05,  # 5cm stability margin 'stability_index': max(0.0, margin_min / 0.2)  # Normalize to [0,1] }"
 },
 {
  "chapter": "Week 11",
  "week": 11,
  "title": "Humanoid Robot Kinematics",
  "heading": "Center of Mass and Zero Moment Point Control",
  "url": "/docs/week11/humanoid-kinematics",
  "text": "return { 'zmp_margin': margin_min, 'com_zmp_distance': com_zmp_distance, 'is_stable': margin_min > 0.05,  # 5cm stability margin 'stability_index': max(0.0, margin_min / 0.2)  # Normalize to [0,1] } def compute_foot_placement_strategy(self, velocity_command: np.ndarray) -> Dict: \"\"\"Compute optimal foot placement for balance during locomotion\"\"\" # Calculate desired foot placement based on velocity command # This implements Capture Point theory for bipedal walking vx, vy = velocity_command[0], velocity_command[1] # Calculate time constant for inverted pendulum omega = math.sqrt(self.gravity / self.com_height) # Calculate time to step step_time = 0.8  # seconds (typical step duration) # Calculate capture point (point where robot needs to step to stop) capture_point_x = vx / omega capture_point_y = vy / omega # Calculate desired foot placement # This is a simplified model - in practice, more complex planning is needed desired_left_foot = np.array([ capture_point_x + 0.1,  # 10cm offset capture_point_y + self.foot_separation / 2, 0.0 ]) desired_right_foot = np.array([ capture_point_x + 0.1,  # 10cm offset capture_point_y - self.foot_separation / 2, 0.0 ])"
 },
 {
  "chapter": "Week 11",
  "week": 11,
  "title": "Humanoid Robot Kinematics",
  "heading": "Center of Mass and Zero Moment Point Control",
  "url": "/docs/week11/humanoid-kinematics",
  "text": "+ 0.1,  # 10cm offset capture_point_y + self.foot_separation / 2, 0.0 ]) desired_right_foot = np.array([ capture_point_x + 0.1,  # 10cm offset capture_point_y - self.foot_separation / 2, 0.0 ]) return { 'left_foot_target': desired_left_foot, 'right_foot_target': desired_right_foot, 'capture_point': np.array([capture_point_x, capture_point_y, 0.0]) }"
 },
 {
  "chapter": "Week 11",
  "week": 11,
  "title": "Humanoid Robot Kinematics",
  "heading": "Walking Pattern Generator",
  "url": "/docs/week11/humanoid-kinematics",
  "text": "class GaitPatternGenerator: \"\"\"Generate walking patterns for humanoid robots\"\"\" def __init__(self): # Gait parameters self.step_length = 0.3  # meters self.step_height = 0.1  # meters (for foot clearance) self.step_duration = 0.8  # seconds per step self.double_support_ratio = 0.1  # 10% double support phase self.stride_width = 0.2  # distance between footprints # Timing parameters self.stance_duration = self.step_duration * (1 - self.double_support_ratio) self.swing_duration = self.step_duration * self.double_support_ratio def generate_walk_pattern(self, velocity_command: np.ndarray, angular_command: float = 0.0) -> Dict: \"\"\"Generate walking pattern based on velocity and angular commands\"\"\" vx, vy, vz = velocity_command # Calculate step frequency based on desired velocity step_frequency = self.calculate_step_frequency(np.linalg.norm([vx, vy])) step_timing = 1.0 / step_frequency # Generate footstep sequence footsteps = self.calculate_footsteps(vx, vy, angular_command, step_timing) # Generate joint trajectories for walking left_leg_trajectory, right_leg_trajectory = self.generate_leg_trajectories( footsteps, step_timing )"
 },
 {
  "chapter": "Week 11",
  "week": 11,
  "title": "Humanoid Robot Kinematics",
  "heading": "Walking Pattern Generator",
  "url": "/docs/week11/humanoid-kinematics",
  "text": "vy, angular_command, step_timing) # Generate joint trajectories for walking left_leg_trajectory, right_leg_trajectory = self.generate_leg_trajectories( footsteps, step_timing ) # Generate arm swing patterns for balance left_arm_pattern, right_arm_pattern = self.generate_arm_swing_patterns( left_leg_trajectory, right_leg_trajectory ) return { 'footsteps': footsteps, 'left_leg_trajectory': left_leg_trajectory, 'right_leg_trajectory': right_leg_trajectory, 'left_arm_pattern': left_arm_pattern, 'right_arm_pattern': right_arm_pattern, 'gait_parameters': { 'step_frequency': step_frequency, 'step_length': self.step_length, 'step_height': self.step_height, 'stride_width': self.stride_width } } def calculate_step_frequency(self, linear_velocity: float) -> float: \"\"\"Calculate appropriate step frequency for given velocity\"\"\" # Simple model: step frequency scales with velocity base_freq = 1.0  # Hz at 0 velocity max_freq = 2.5  # Hz at maximum walking speed max_velocity = 1.0  # m/s maximum walking speed # Scale frequency with velocity scaled_freq = base_freq + (linear_velocity / max_velocity) * (max_freq - base_freq) return min(scaled_freq, max_freq)"
 },
 {
  "chapter": "Week 11",
  "week": 11,
  "title": "Humanoid Robot Kinematics",
  "heading": "Walking Pattern Generator",
  "url": "/docs/week11/humanoid-kinematics",
  "text": "max_velocity = 1.0  # m/s maximum walking speed # Scale frequency with velocity scaled_freq = base_freq + (linear_velocity / max_velocity) * (max_freq - base_freq) return min(scaled_freq, max_freq) def calculate_footsteps(self, vx: float, vy: float, omega: float, step_timing: float) -> List[Dict]: \"\"\"Calculate sequence of footsteps for walking\"\"\" footsteps = [] # Calculate number of steps to plan ahead num_steps = 10 # Current robot position and orientation current_x, current_y, current_theta = 0.0, 0.0, 0.0 # Plan alternating footsteps for i in range(num_steps): # Calculate movement for this step dx = vx * step_timing dy = vy * step_timing dtheta = omega * step_timing # Determine which foot to step with (alternating) is_left_step = (i % 2) == 0"
 },
 {
  "chapter": "Week 11",
  "week": 11,
  "title": "Humanoid Robot Kinematics",
  "heading": "Walking Pattern Generator",
  "url": "/docs/week11/humanoid-kinematics",
  "text": "# Calculate movement for this step dx = vx * step_timing dy = vy * step_timing dtheta = omega * step_timing # Determine which foot to step with (alternating) is_left_step = (i % 2) == 0 # Calculate target foot position if is_left_step: # Left foot moves forward and maintains lateral position foot_x = current_x + dx * math.cos(current_theta) - dy * math.sin(current_theta) foot_y = current_y + dx * math.sin(current_theta) + dy * math.cos(current_theta) + self.stride_width / 2 foot_z = 0.0 else: # Right foot moves forward and maintains lateral position foot_x = current_x + dx * math.cos(current_theta) - dy * math.sin(current_theta) foot_y = current_y + dx * math.sin(current_theta) + dy * math.cos(current_theta) - self.stride_width / 2 foot_z = 0.0 # Add step to sequence footsteps.append({ 'step_number': i, 'foot': 'left' if is_left_step else 'right', 'position': np.array([foot_x, foot_y, foot_z]), 'timing': i * step_timing, 'orientation': current_theta + dtheta, 'step_type': 'normal'  # Could be 'turn', 'sidestep', etc. })"
 },
 {
  "chapter": "Week 11",
  "week": 11,
  "title": "Humanoid Robot Kinematics",
  "heading": "Walking Pattern Generator",
  "url": "/docs/week11/humanoid-kinematics",
  "text": "else 'right', 'position': np.array([foot_x, foot_y, foot_z]), 'timing': i * step_timing, 'orientation': current_theta + dtheta, 'step_type': 'normal'  # Could be 'turn', 'sidestep', etc. }) # Update robot position for next step calculation current_x += dx * math.cos(current_theta) - dy * math.sin(current_theta) current_y += dx * math.sin(current_theta) + dy * math.cos(current_theta) current_theta += dtheta return footsteps def generate_leg_trajectories(self, footsteps: List[Dict], step_timing: float) -> Tuple[np.ndarray, np.ndarray]: \"\"\"Generate joint trajectories for leg movement\"\"\" # Calculate trajectory duration total_time = len(footsteps) * step_timing dt = 0.01  # 100 Hz time_points = np.arange(0, total_time, dt) # Initialize trajectory arrays num_joints = 6  # hip_yaw, hip_roll, hip_pitch, knee, ankle_pitch, ankle_roll left_trajectory = np.zeros((len(time_points), num_joints)) right_trajectory = np.zeros((len(time_points), num_joints)) # Generate trajectories using interpolating splines for t_idx, t in enumerate(time_points): # Determine current gait phase step_idx = int(t / step_timing) if step_idx >= len(footsteps): step_idx = len(footsteps) - 1"
 },
 {
  "chapter": "Week 11",
  "week": 11,
  "title": "Humanoid Robot Kinematics",
  "heading": "Walking Pattern Generator",
  "url": "/docs/week11/humanoid-kinematics",
  "text": "using interpolating splines for t_idx, t in enumerate(time_points): # Determine current gait phase step_idx = int(t / step_timing) if step_idx >= len(footsteps): step_idx = len(footsteps) - 1 # Get current step information current_step = footsteps[step_idx] # Generate leg movement based on gait phase phase_in_step = (t % step_timing) / step_timing if current_step['foot'] == 'left': # Left leg is swing leg, right leg is stance leg left_pos = self.calculate_swing_trajectory( current_step['position'], phase_in_step, 'left' ) right_pos = self.calculate_stance_trajectory( current_step['position'], phase_in_step, 'right' ) else: # Right leg is swing leg, left leg is stance leg left_pos = self.calculate_stance_trajectory( current_step['position'], phase_in_step, 'left' ) right_pos = self.calculate_swing_trajectory( current_step['position'], phase_in_step, 'right' ) # Convert foot positions to joint angles using inverse kinematics left_joints = self.foot_position_to_joints(left_pos, 'left') right_joints = self.foot_position_to_joints(right_pos, 'right') left_trajectory[t_idx] = left_joints right_trajectory[t_idx] = right_joints return left_trajectory, right_trajectory"
 },
 {
  "chapter": "Week 11",
  "week": 11,
  "title": "Humanoid Robot Kinematics",
  "heading": "Walking Pattern Generator",
  "url": "/docs/week11/humanoid-kinematics",
  "text": "'left') right_joints = self.foot_position_to_joints(right_pos, 'right') left_trajectory[t_idx] = left_joints right_trajectory[t_idx] = right_joints return left_trajectory, right_trajectory def calculate_swing_trajectory(self, target_pos: np.ndarray, phase: float, leg_side: str) -> np.ndarray: \"\"\"Calculate swing leg trajectory with foot clearance\"\"\" # Use cubic spline for smooth trajectory # Swing phase: lift foot, move forward, lower foot if phase < 0.3:  # Lift phase (30% of swing) lift_ratio = phase / 0.3 height = self.step_height * (3 * lift_ratio**2 - 2 * lift_ratio**3) x_pos = target_pos[0] - self.step_length * (1 - lift_ratio) y_pos = target_pos[1] elif phase < 0.7:  # Forward phase (40% of swing) forward_ratio = (phase - 0.3) / 0.4 height = self.step_height x_pos = target_pos[0] - self.step_length * (1 - 0.3) + self.step_length * forward_ratio y_pos = target_pos[1] else:  # Lower phase (30% of swing) lower_ratio = (phase - 0.7) / 0.3 height = self.step_height * (1 - (3 * lower_ratio**2 - 2 * lower_ratio**3)) x_pos = target_pos[0] y_pos = target_pos[1] return np.array([x_pos, y_pos, height])"
 },
 {
  "chapter": "Week 11",
  "week": 11,
  "title": "Humanoid Robot Kinematics",
  "heading": "Walking Pattern Generator",
  "url": "/docs/week11/humanoid-kinematics",
  "text": "lower_ratio = (phase - 0.7) / 0.3 height = self.step_height * (1 - (3 * lower_ratio**2 - 2 * lower_ratio**3)) x_pos = target_pos[0] y_pos = target_pos[1] return np.array([x_pos, y_pos, height]) def calculate_stance_trajectory(self, target_pos: np.ndarray, phase: float, leg_side: str) -> np.ndarray: \"\"\"Calculate stance leg trajectory (remains in contact)\"\"\" # Stance leg remains in contact with ground during stance phase # May adjust slightly for balance stance_pos = target_pos.copy() # Small adjustments for balance during stance balance_adjustment = 0.01 * math.sin(2 * math.pi * phase)  # Small oscillation stance_pos[2] += balance_adjustment  # Height adjustment return stance_pos def foot_position_to_joints(self, foot_pos: np.ndarray, leg_side: str) -> np.ndarray: \"\"\"Convert foot position to joint angles using inverse kinematics\"\"\" # This is a simplified 3D position to joint angle conversion # In practice, this would use the full IK solver # For demonstration, we'll use a simple analytical solution # for a 3-link leg (hip, knee, ankle) in the sagittal plane x, y, z = foot_pos # Calculate leg length (simplified) leg_length = 0.8  # Sum of thigh and shin lengths"
 },
 {
  "chapter": "Week 11",
  "week": 11,
  "title": "Humanoid Robot Kinematics",
  "heading": "Walking Pattern Generator",
  "url": "/docs/week11/humanoid-kinematics",
  "text": "use a simple analytical solution # for a 3-link leg (hip, knee, ankle) in the sagittal plane x, y, z = foot_pos # Calculate leg length (simplified) leg_length = 0.8  # Sum of thigh and shin lengths # Calculate hip pitch angle hip_pitch = math.atan2(z, x) if x != 0 else 0 # Calculate knee angle based on leg extension distance = math.sqrt(x**2 + z**2) if distance < leg_length: # Leg can reach target knee_angle = math.pi - 2 * math.asin(distance / leg_length) else: # Target too far, extend leg fully knee_angle = 0 # Calculate ankle angle for proper foot orientation ankle_pitch = -hip_pitch - knee_angle # For full 6 DOF leg, we would need a complete IK solution # This is a simplified 3 DOF solution if leg_side == 'left': return np.array([0, 0, hip_pitch, knee_angle, ankle_pitch, 0])  # [hip_yaw, hip_roll, hip_pitch, knee, ankle_pitch, ankle_roll] else: return np.array([0, 0, hip_pitch, knee_angle, ankle_pitch, 0])"
 },
 {
  "chapter": "Week 11",
  "week": 11,
  "title": "Humanoid Robot Kinematics",
  "heading": "Walking Pattern Generator",
  "url": "/docs/week11/humanoid-kinematics",
  "text": "return np.array([0, 0, hip_pitch, knee_angle, ankle_pitch, 0])  # [hip_yaw, hip_roll, hip_pitch, knee, ankle_pitch, ankle_roll] else: return np.array([0, 0, hip_pitch, knee_angle, ankle_pitch, 0]) def generate_arm_swing_patterns(self, left_leg_traj: np.ndarray, right_leg_traj: np.ndarray) -> Tuple[np.ndarray, np.ndarray]: \"\"\"Generate arm swing patterns to maintain balance during walking\"\"\" # Arm swings oppose leg movements for balance # Left arm swings opposite to right leg, right arm swings opposite to left leg num_time_steps = len(left_leg_traj) num_arm_joints = 6  # shoulder_pitch, shoulder_roll, shoulder_yaw, elbow, wrist_pitch, wrist_yaw left_arm_traj = np.zeros((num_time_steps, num_arm_joints)) right_arm_traj = np.zeros((num_time_steps, num_arm_joints)) for i in range(num_time_steps): # Calculate phase of gait cycle gait_phase = (i * 0.01) % (2 * self.step_duration) / (2 * self.step_duration) # Left arm opposes right leg left_arm_swing = math.sin(2 * math.pi * gait_phase + math.pi) * 0.2  # 0.2 rad swing amplitude left_arm_traj[i, 0] = 0.1 + left_arm_swing  # Add neutral position offset"
 },
 {
  "chapter": "Week 11",
  "week": 11,
  "title": "Humanoid Robot Kinematics",
  "heading": "Walking Pattern Generator",
  "url": "/docs/week11/humanoid-kinematics",
  "text": "# Left arm opposes right leg left_arm_swing = math.sin(2 * math.pi * gait_phase + math.pi) * 0.2  # 0.2 rad swing amplitude left_arm_traj[i, 0] = 0.1 + left_arm_swing  # Add neutral position offset # Right arm opposes left leg right_arm_swing = math.sin(2 * math.pi * gait_phase) * 0.2 right_arm_traj[i, 0] = 0.1 + right_arm_swing  # Add neutral position offset # Add slight elbow movement for natural arm swing left_arm_traj[i, 3] = 0.1 + math.sin(2 * math.pi * gait_phase + math.pi) * 0.05 right_arm_traj[i, 3] = 0.1 + math.sin(2 * math.pi * gait_phase) * 0.05 return left_arm_traj, right_arm_traj"
 },
 {
  "chapter": "Week 11",
  "week": 11,
  "title": "Humanoid Robot Kinematics",
  "heading": "Hands-on Exercise",
  "url": "/docs/week11/humanoid-kinematics",
  "text": "Implement a complete humanoid interaction system: 1. Create a kinematics model for a humanoid robot 2. Implement inverse kinematics solvers for arms and legs 3. Design a balance controller using ZMP principles 4. Generate natural walking patterns with gait planning 5. Integrate with perception systems for obstacle avoidance 6. Test with Isaac Sim or Gazebo simulation"
 },
 {
  "chapter": "Week 11",
  "week": 11,
  "title": "Humanoid Robot Kinematics",
  "heading": "Review Questions",
  "url": "/docs/week11/humanoid-kinematics",
  "text": "1. What are the main challenges in humanoid robot kinematics compared to simpler robots? 2. How does Zero Moment Point (ZMP) control enable stable bipedal locomotion? 3. What role does inverse kinematics play in humanoid manipulation? 4. How do arm swing patterns contribute to balance during walking?"
 },
 {
  "chapter": "Week 11",
  "week": 11,
  "title": "Humanoid Robot Kinematics",
  "heading": "Check Your Understanding",
  "url": "/docs/week11/humanoid-kinematics",
  "text": "<Quiz quizId=\"humanoid-kinematics\" questions={HUMANOID_QUIZZES['humanoid-kinematics'].questions} />"
 },
 {
  "chapter": "Week 11",
  "week": 11,
  "title": "Humanoid Robot Kinematics",
  "heading": "Further Reading",
  "url": "/docs/week11/humanoid-kinematics",
  "text": "- \"Humanoid Robotics: A Reference\" by Veloso - \"Bipedal Locomotion: Modeling, Simulation, Control\" by Goswami & Vadakkepat - \"Robotics: Control, Sensing, Vision, and Intelligence\" by Fu, Gonzalez, and Lee - \"Dynamic Walking in Humanoid Robots\" by Kajita et al."
 },
 {
  "chapter": "Week 12",
  "week": 12,
  "title": "Humanoid Robot Development: Kinematics, Dynamics, and Control",
  "heading": "",
  "url": "/docs/week12/humanoid-development",
  "text": "This chapter covers humanoid robot development focusing on kinematics, dynamics, bipedal locomotion, balance control, and natural human-robot interaction design as specified in the course requirements."
 },
 {
  "chapter": "Week 12",
  "week": 12,
  "title": "Humanoid Robot Development: Kinematics, Dynamics, and Control",
  "heading": "Learning Objectives",
  "url": "/docs/week12/humanoid-development",
  "text": "By the end of this week, you will be able to: - Implement humanoid robot kinematics and dynamics - Design bipedal locomotion and balance control systems - Create manipulation and grasping systems for humanoid hands - Develop natural human-robot interaction protocols - Apply control algorithms for humanoid movement"
 },
 {
  "chapter": "Week 12",
  "week": 12,
  "title": "Humanoid Robot Development: Kinematics, Dynamics, and Control",
  "heading": "Prerequisites",
  "url": "/docs/week12/humanoid-development",
  "text": "- Understanding of AI-robot brains (Week 9) - Knowledge of sensor fusion for Physical AI (Week 11) - Familiarity with Isaac ROS (Week 10) - Basic understanding of robot control theory"
 },
 {
  "chapter": "Week 12",
  "week": 12,
  "title": "Humanoid Robot Development: Kinematics, Dynamics, and Control",
  "heading": "Introduction to Humanoid Robots",
  "url": "/docs/week12/humanoid-development",
  "text": "Humanoid robots are designed to mimic human form and function, offering several advantages: - **Human-compatible environments**: Can operate in spaces designed for humans - **Natural interaction**: Humans find them more approachable and intuitive to interact with - **Versatile manipulation**: Human-like hands enable dexterous manipulation - **Social acceptance**: More readily accepted in human-centered environments"
 },
 {
  "chapter": "Week 12",
  "week": 12,
  "title": "Humanoid Robot Development: Kinematics, Dynamics, and Control",
  "heading": "Key Challenges in Humanoid Development",
  "url": "/docs/week12/humanoid-development",
  "text": "1. **Bipedal Locomotion**: Maintaining balance on two legs 2. **Complex Kinematics**: Many degrees of freedom (DOF) requiring sophisticated control 3. **Dynamic Stability**: Managing center of mass and zero moment point (ZMP) 4. **Real-time Control**: Meeting strict timing requirements for stability 5. **Safety**: Ensuring safe interaction with humans and environment"
 },
 {
  "chapter": "Week 12",
  "week": 12,
  "title": "Humanoid Robot Development: Kinematics, Dynamics, and Control",
  "heading": "Forward and Inverse Kinematics for Humanoid Robots",
  "url": "/docs/week12/humanoid-development",
  "text": "from typing import List, Tuple, Dict from dataclasses import dataclass @dataclass class JointLimits: \"\"\"Joint limits for humanoid robot\"\"\" min_angle: float max_angle: float max_velocity: float max_torque: float class HumanoidKinematics: \"\"\"Kinematics for humanoid robot with 2 arms, 2 legs, and head\"\"\" def __init__(self): # Define humanoid structure (simplified for clarity) self.links = { 'torso': {'length': 0.6, 'mass': 10.0}, 'left_upper_arm': {'length': 0.3, 'mass': 2.0}, 'left_lower_arm': {'length': 0.3, 'mass': 1.5}, 'right_upper_arm': {'length': 0.3, 'mass': 2.0}, 'right_lower_arm': {'length': 0.3, 'mass': 1.5}, 'left_upper_leg': {'length': 0.4, 'mass': 3.0}, 'left_lower_leg': {'length': 0.4, 'mass': 2.5}, 'right_upper_leg': {'length': 0.4, 'mass': 3.0}, 'right_lower_leg': {'length': 0.4, 'mass': 2.5} } # Define joint limits self.joint_limits = self.define_joint_limits() # Define DH parameters for each limb self.dh_params = self.define_dh_parameters() def define_joint_limits(self) -> Dict[str, JointLimits]: \"\"\"Define joint limits for humanoid robot\"\"\" return { # Neck joints 'neck_yaw': JointLimits(-0.5, 0.5, 1.0, 10.0), 'neck_pitch': JointLimits(-0.5, 0.5, 1.0, 10.0),"
 },
 {
  "chapter": "Week 12",
  "week": 12,
  "title": "Humanoid Robot Development: Kinematics, Dynamics, and Control",
  "heading": "Forward and Inverse Kinematics for Humanoid Robots",
  "url": "/docs/week12/humanoid-development",
  "text": "-> Dict[str, JointLimits]: \"\"\"Define joint limits for humanoid robot\"\"\" return { # Neck joints 'neck_yaw': JointLimits(-0.5, 0.5, 1.0, 10.0), 'neck_pitch': JointLimits(-0.5, 0.5, 1.0, 10.0), # Left arm joints 'left_shoulder_pitch': JointLimits(-2.0, 2.0, 2.0, 50.0), 'left_shoulder_roll': JointLimits(-0.5, 1.5, 2.0, 50.0), 'left_shoulder_yaw': JointLimits(-2.0, 1.0, 2.0, 50.0), 'left_elbow': JointLimits(-2.0, 0.0, 2.0, 40.0), 'left_wrist_pitch': JointLimits(-1.0, 1.0, 1.0, 20.0), 'left_wrist_yaw': JointLimits(-1.0, 1.0, 1.0, 20.0), # Right arm joints 'right_shoulder_pitch': JointLimits(-2.0, 2.0, 2.0, 50.0), 'right_shoulder_roll': JointLimits(-1.5, 0.5, 2.0, 50.0), 'right_shoulder_yaw': JointLimits(-1.0, 2.0, 2.0, 50.0), 'right_elbow': JointLimits(0.0, 2.0, 2.0, 40.0), 'right_wrist_pitch': JointLimits(-1.0, 1.0, 1.0, 20.0), 'right_wrist_yaw': JointLimits(-1.0, 1.0, 1.0, 20.0),"
 },
 {
  "chapter": "Week 12",
  "week": 12,
  "title": "Humanoid Robot Development: Kinematics, Dynamics, and Control",
  "heading": "Forward and Inverse Kinematics for Humanoid Robots",
  "url": "/docs/week12/humanoid-development",
  "text": "JointLimits(-1.0, 2.0, 2.0, 50.0), 'right_elbow': JointLimits(0.0, 2.0, 2.0, 40.0), 'right_wrist_pitch': JointLimits(-1.0, 1.0, 1.0, 20.0), 'right_wrist_yaw': JointLimits(-1.0, 1.0, 1.0, 20.0), # Left leg joints 'left_hip_yaw': JointLimits(-0.4, 0.4, 1.0, 100.0), 'left_hip_roll': JointLimits(-0.5, 0.5, 1.0, 100.0), 'left_hip_pitch': JointLimits(-1.5, 0.5, 1.0, 100.0), 'left_knee': JointLimits(0.0, 2.5, 1.0, 100.0), 'left_ankle_pitch': JointLimits(-0.5, 0.5, 0.5, 50.0), 'left_ankle_roll': JointLimits(-0.3, 0.3, 0.5, 50.0), # Right leg joints 'right_hip_yaw': JointLimits(-0.4, 0.4, 1.0, 100.0), 'right_hip_roll': JointLimits(-0.5, 0.5, 1.0, 100.0), 'right_hip_pitch': JointLimits(-1.5, 0.5, 1.0, 100.0), 'right_knee': JointLimits(0.0, 2.5, 1.0, 100.0), 'right_ankle_pitch': JointLimits(-0.5, 0.5, 0.5, 50.0), 'right_ankle_roll': JointLimits(-0.3, 0.3, 0.5, 50.0) }"
 },
 {
  "chapter": "Week 12",
  "week": 12,
  "title": "Humanoid Robot Development: Kinematics, Dynamics, and Control",
  "heading": "Forward and Inverse Kinematics for Humanoid Robots",
  "url": "/docs/week12/humanoid-development",
  "text": "JointLimits(-1.5, 0.5, 1.0, 100.0), 'right_knee': JointLimits(0.0, 2.5, 1.0, 100.0), 'right_ankle_pitch': JointLimits(-0.5, 0.5, 0.5, 50.0), 'right_ankle_roll': JointLimits(-0.3, 0.3, 0.5, 50.0) } def define_dh_parameters(self) -> Dict[str, List[Dict]]: \"\"\"Define DH parameters for each limb\"\"\" return { 'left_arm': [ {'a': 0, 'alpha': -np.pi/2, 'd': 0.1, 'theta': 0},  # Shoulder joint 1 {'a': 0, 'alpha': np.pi/2, 'd': 0, 'theta': 0},     # Shoulder joint 2 {'a': 0.3, 'alpha': 0, 'd': 0, 'theta': 0},         # Shoulder joint 3 {'a': 0, 'alpha': -np.pi/2, 'd': 0, 'theta': 0},    # Elbow joint {'a': 0, 'alpha': np.pi/2, 'd': 0.3, 'theta': 0},   # Wrist joint 1 {'a': 0, 'alpha': 0, 'd': 0, 'theta': 0}            # Wrist joint 2 ], 'right_arm': [ {'a': 0, 'alpha': -np.pi/2, 'd': 0.1, 'theta': 0},  # Shoulder joint 1 {'a': 0, 'alpha': np.pi/2, 'd': 0, 'theta': 0},     # Shoulder joint 2 {'a': 0.3, 'alpha': 0, 'd': 0, 'theta': 0},         # Shoulder joint 3 {'a': 0, 'alpha': -np.pi/2, 'd': 0, 'theta': 0},    # Elbow joint {'a': 0, 'alpha': np.pi/2, 'd': 0.3, 'theta': 0},   # Wrist joint 1 {'a': 0, 'alpha': 0, 'd': 0, 'theta': 0}            # Wrist joint 2 ], 'left_leg': [ {'a': 0, 'alpha': 0, 'd': 0, 'theta': 0},           # Hip joint 1 {'a': 0, 'alpha': -np.pi/2, 'd': 0, 'theta': 0},    # Hip joint 2 {'a': 0, 'alpha': np.pi/2, 'd': -0.4, 'theta': 0},  # Hip joint 3 {'a': 0, 'alpha': 0, 'd': -0.4, 'theta': 0},        # Knee joint {'a': 0, 'alpha': 0, 'd': 0, 'theta': 0}            # Ankle joint ], 'right_leg': [ {'a': 0, 'alpha': 0, 'd': 0, 'theta': 0},           # Hip joint 1 {'a': 0, 'alpha': -np.pi/2, 'd': 0, 'theta': 0},    # Hip joint 2 {'a': 0, 'alpha': np.pi/2, 'd': -0.4, 'theta': 0},  # Hip joint 3 {'a': 0, 'alpha': 0, 'd': -0.4, 'theta': 0},        # Knee joint {'a': 0, 'alpha': 0, 'd': 0, 'theta': 0}            # Ankle joint ] }"
 },
 {
  "chapter": "Week 12",
  "week": 12,
  "title": "Humanoid Robot Development: Kinematics, Dynamics, and Control",
  "heading": "Forward and Inverse Kinematics for Humanoid Robots",
  "url": "/docs/week12/humanoid-development",
  "text": "0, 'alpha': np.pi/2, 'd': -0.4, 'theta': 0},  # Hip joint 3 {'a': 0, 'alpha': 0, 'd': -0.4, 'theta': 0},        # Knee joint {'a': 0, 'alpha': 0, 'd': 0, 'theta': 0}            # Ankle joint ] } def dh_transform(self, a: float, alpha: float, d: float, theta: float) -> np.ndarray: \"\"\"Calculate Denavit-Hartenberg transformation matrix\"\"\" ct, st = math.cos(theta), math.sin(theta) ca, sa = math.cos(alpha), math.sin(alpha) T = np.array([ [ct, -st * ca, st * sa, a * ct], [st, ct * ca, -ct * sa, a * st], [0, sa, ca, d], [0, 0, 0, 1] ]) return T def forward_kinematics_arm(self, joint_angles: List[float], arm_type: str) -> Dict[str, np.ndarray]: \"\"\"Calculate forward kinematics for arm\"\"\" if arm_type not in ['left_arm', 'right_arm']: raise ValueError(\"Arm type must be 'left_arm' or 'right_arm'\") dh_params = self.dh_params[arm_type] transforms = [] current_transform = np.eye(4)  # Start with identity matrix for i, (dh, angle) in enumerate(zip(dh_params, joint_angles)): # Update theta with joint angle modified_dh = dh.copy() modified_dh['theta'] = angle"
 },
 {
  "chapter": "Week 12",
  "week": 12,
  "title": "Humanoid Robot Development: Kinematics, Dynamics, and Control",
  "heading": "Forward and Inverse Kinematics for Humanoid Robots",
  "url": "/docs/week12/humanoid-development",
  "text": "= np.eye(4)  # Start with identity matrix for i, (dh, angle) in enumerate(zip(dh_params, joint_angles)): # Update theta with joint angle modified_dh = dh.copy() modified_dh['theta'] = angle # Calculate transform for this joint joint_transform = self.dh_transform( modified_dh['a'], modified_dh['alpha'], modified_dh['d'], modified_dh['theta'] ) # Accumulate transforms current_transform = current_transform @ joint_transform transforms.append(current_transform.copy()) return { 'shoulder': transforms[2] if len(transforms) > 2 else transforms[-1],  # After 3 DOF shoulder 'elbow': transforms[3] if len(transforms) > 3 else transforms[-1],    # After elbow 'wrist': transforms[4] if len(transforms) > 4 else transforms[-1],    # After wrist joints 'hand': transforms[-1]  # Final hand position } def forward_kinematics_leg(self, joint_angles: List[float], leg_type: str) -> Dict[str, np.ndarray]: \"\"\"Calculate forward kinematics for leg\"\"\" if leg_type not in ['left_leg', 'right_leg']: raise ValueError(\"Leg type must be 'left_leg' or 'right_leg'\") dh_params = self.dh_params[leg_type] transforms = [] current_transform = np.eye(4)  # Start with identity matrix"
 },
 {
  "chapter": "Week 12",
  "week": 12,
  "title": "Humanoid Robot Development: Kinematics, Dynamics, and Control",
  "heading": "Forward and Inverse Kinematics for Humanoid Robots",
  "url": "/docs/week12/humanoid-development",
  "text": "'right_leg']: raise ValueError(\"Leg type must be 'left_leg' or 'right_leg'\") dh_params = self.dh_params[leg_type] transforms = [] current_transform = np.eye(4)  # Start with identity matrix for i, (dh, angle) in enumerate(zip(dh_params, joint_angles)): # Update theta with joint angle modified_dh = dh.copy() modified_dh['theta'] = angle # Calculate transform for this joint joint_transform = self.dh_transform( modified_dh['a'], modified_dh['alpha'], modified_dh['d'], modified_dh['theta'] ) # Accumulate transforms current_transform = current_transform @ joint_transform transforms.append(current_transform.copy()) return { 'hip': transforms[2] if len(transforms) > 2 else transforms[-1],    # After hip joints 'knee': transforms[3] if len(transforms) > 3 else transforms[-1],  # After knee 'ankle': transforms[4] if len(transforms) > 4 else transforms[-1], # After ankle 'foot': transforms[-1]  # Final foot position } def inverse_kinematics_arm(self, target_pose: np.ndarray, arm_type: str, current_angles: List[float] = None) -> List[float]: \"\"\"Calculate inverse kinematics for arm using Jacobian transpose method\"\"\" if current_angles is None: current_angles = [0.0] * 6  # Default joint angles"
 },
 {
  "chapter": "Week 12",
  "week": 12,
  "title": "Humanoid Robot Development: Kinematics, Dynamics, and Control",
  "heading": "Forward and Inverse Kinematics for Humanoid Robots",
  "url": "/docs/week12/humanoid-development",
  "text": "List[float] = None) -> List[float]: \"\"\"Calculate inverse kinematics for arm using Jacobian transpose method\"\"\" if current_angles is None: current_angles = [0.0] * 6  # Default joint angles # Use iterative Jacobian transpose method max_iterations = 100 tolerance = 0.001 current_angles = np.array(current_angles) for iteration in range(max_iterations): # Calculate current end-effector position fk_result = self.forward_kinematics_arm(current_angles.tolist(), arm_type) current_pose = fk_result['hand'] # Calculate error pos_error = target_pose[:3, 3] - current_pose[:3, 3] rot_error = self.rotation_matrix_to_axis_angle( target_pose[:3, :3] @ current_pose[:3, :3].T ) total_error = np.concatenate([pos_error, rot_error[:3]]) if np.linalg.norm(total_error) < tolerance: break  # Solution found # Calculate Jacobian jacobian = self.calculate_jacobian_arm(current_angles, arm_type) # Calculate joint delta using Jacobian transpose joint_delta = jacobian.T @ total_error * 0.1  # Learning rate # Update joint angles current_angles = current_angles + joint_delta"
 },
 {
  "chapter": "Week 12",
  "week": 12,
  "title": "Humanoid Robot Development: Kinematics, Dynamics, and Control",
  "heading": "Forward and Inverse Kinematics for Humanoid Robots",
  "url": "/docs/week12/humanoid-development",
  "text": "arm_type) # Calculate joint delta using Jacobian transpose joint_delta = jacobian.T @ total_error * 0.1  # Learning rate # Update joint angles current_angles = current_angles + joint_delta # Apply joint limits for i, angle in enumerate(current_angles): joint_name = self.get_joint_name(arm_type, i) limits = self.joint_limits[joint_name] current_angles[i] = np.clip(angle, limits.min_angle, limits.max_angle) return current_angles.tolist() def calculate_jacobian_arm(self, joint_angles: np.ndarray, arm_type: str) -> np.ndarray: \"\"\"Calculate the 6x6 Jacobian for the arm (hand linear + angular velocity vs joint velocities) by central finite differences of the forward kinematics above.\"\"\" eps = 1e-6 angles = np.asarray(joint_angles, dtype=float) jacobian = np.zeros((6, 6)) for i in range(6): plus = angles.copy() plus[i] += eps minus = angles.copy() minus[i] -= eps pose_plus = self.forward_kinematics_arm(plus.tolist(), arm_type)['hand'] pose_minus = self.forward_kinematics_arm(minus.tolist(), arm_type)['hand'] # Linear part: change in hand position jacobian[:3, i] = (pose_plus[:3, 3] - pose_minus[:3, 3]) / (2 * eps)"
 },
 {
  "chapter": "Week 12",
  "week": 12,
  "title": "Humanoid Robot Development: Kinematics, Dynamics, and Control",
  "heading": "Forward and Inverse Kinematics for Humanoid Robots",
  "url": "/docs/week12/humanoid-development",
  "text": "pose_minus = self.forward_kinematics_arm(minus.tolist(), arm_type)['hand'] # Linear part: change in hand position jacobian[:3, i] = (pose_plus[:3, 3] - pose_minus[:3, 3]) / (2 * eps) # Angular part: change in hand orientation, as a rotation vector jacobian[3:, i] = self.rotation_matrix_to_axis_angle( pose_plus[:3, :3] @ pose_minus[:3, :3].T ) / (2 * eps) return jacobian def rotation_matrix_to_axis_angle(self, R: np.ndarray) -> np.ndarray: \"\"\"Convert rotation matrix to axis-angle representation\"\"\" angle = np.arccos(np.clip((np.trace(R) - 1) / 2, -1, 1)) if abs(angle) < 1e-6:  # Very small rotation return np.zeros(3) axis = np.array([ R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1] ]) / (2 * np.sin(angle)) return axis * angle def get_joint_name(self, arm_type: str, joint_index: int) -> str: \"\"\"Get joint name for a specific arm and joint index\"\"\" joint_names = { 'left_arm': [ 'left_shoulder_pitch', 'left_shoulder_roll', 'left_shoulder_yaw', 'left_elbow', 'left_wrist_pitch', 'left_wrist_yaw' ], 'right_arm': [ 'right_shoulder_pitch', 'right_shoulder_roll', 'right_shoulder_yaw', 'right_elbow', 'right_wrist_pitch', 'right_wrist_yaw' ] } return joint_names[arm_type][joint_index]"
 },
 {
  "chapter": "Week 12",
  "week": 12,
  "title": "Humanoid Robot Development: Kinematics, Dynamics, and Control",
  "heading": "Center of Mass and Zero Moment Point Control",
  "url": "/docs/week12/humanoid-development",
  "text": "class BalanceController: \"\"\"Balance controller for humanoid robots using ZMP and CoM control\"\"\" def __init__(self): # Robot physical parameters self.com_height = 0.85  # Center of mass height (meters) self.foot_separation = 0.2  # Lateral foot separation (meters) self.gravity = 9.81 # Balance control parameters self.com_tracking_gain = 10.0 self.zmp_tracking_gain = 5.0 self.ankle_strategy_gain = 20.0 self.hip_strategy_gain = 15.0 self.com_admittance_gain = 5.0 # Support polygon parameters self.support_polygon = self.calculate_support_polygon() # Balance state self.com_position = np.array([0.0, 0.0, self.com_height]) self.com_velocity = np.array([0.0, 0.0, 0.0]) self.com_acceleration = np.array([0.0, 0.0, 0.0]) self.zmp_position = np.array([0.0, 0.0]) self.current_support_state = 'double'  # 'left', 'right', or 'double'"
 },
 {
  "chapter": "Week 12",
  "week": 12,
  "title": "Humanoid Robot Development: Kinematics, Dynamics, and Control",
  "heading": "Center of Mass and Zero Moment Point Control",
  "url": "/docs/week12/humanoid-development",
  "text": "= np.array([0.0, 0.0, 0.0]) self.com_acceleration = np.array([0.0, 0.0, 0.0]) self.zmp_position = np.array([0.0, 0.0]) self.current_support_state = 'double'  # 'left', 'right', or 'double' def calculate_support_polygon(self) -> Dict: \"\"\"Calculate current support polygon based on foot positions\"\"\" # Define support polygon as convex hull of feet contact points # For bipedal: rectangle around both feet return { 'left_front': np.array([0.15, self.foot_separation/2, 0]), 'left_back': np.array([-0.15, self.foot_separation/2, 0]), 'right_front': np.array([0.15, -self.foot_separation/2, 0]), 'right_back': np.array([-0.15, -self.foot_separation/2, 0]), 'center': np.array([0, 0, 0]), 'area': self.foot_separation * 0.3  # Approximate support area } def compute_balance_control(self, robot_state: Dict, dt: float) -> Dict: \"\"\"Compute balance control commands based on current state\"\"\" # Get current CoM position and velocity current_com = robot_state.get('com_position', self.com_position) current_com_vel = robot_state.get('com_velocity', self.com_velocity) current_com_acc = robot_state.get('com_acceleration', self.com_acceleration)"
 },
 {
  "chapter": "Week 12",
  "week": 12,
  "title": "Humanoid Robot Development: Kinematics, Dynamics, and Control",
  "heading": "Center of Mass and Zero Moment Point Control",
  "url": "/docs/week12/humanoid-development",
  "text": "= robot_state.get('com_position', self.com_position) current_com_vel = robot_state.get('com_velocity', self.com_velocity) current_com_acc = robot_state.get('com_acceleration', self.com_acceleration) # Get foot positions and contact states left_foot_pos = robot_state.get('left_foot_position', np.array([0.0, 0.1, 0.0])) right_foot_pos = robot_state.get('right_foot_position', np.array([0.0, -0.1, 0.0])) left_contact = robot_state.get('left_foot_contact', True) right_contact = robot_state.get('right_foot_contact', True) # Update support state self.current_support_state = self.determine_support_state(left_contact, right_contact) # Calculate Zero Moment Point (ZMP) zmp = self.calculate_zmp(current_com, current_com_vel, current_com_acc) # Calculate desired ZMP based on gait phase and stability requirements desired_zmp = self.calculate_desired_zmp(robot_state, dt) # Calculate ZMP error zmp_error = desired_zmp - zmp[:2]  # Only x, y components # Calculate CoM tracking error com_error = desired_zmp - current_com[:2]"
 },
 {
  "chapter": "Week 12",
  "week": 12,
  "title": "Humanoid Robot Development: Kinematics, Dynamics, and Control",
  "heading": "Center of Mass and Zero Moment Point Control",
  "url": "/docs/week12/humanoid-development",
  "text": "= self.calculate_desired_zmp(robot_state, dt) # Calculate ZMP error zmp_error = desired_zmp - zmp[:2]  # Only x, y components # Calculate CoM tracking error com_error = desired_zmp - current_com[:2] # Balance control commands using multiple strategies ankle_control = self.ankle_strategy(zmp_error, current_com) hip_control = self.hip_strategy(com_error, current_com_vel) com_control = self.com_admittance_control(com_error, current_com_vel) # Combine balance strategies balance_commands = { 'ankle_control': ankle_control, 'hip_control': hip_control, 'com_control': com_control, 'combined_control': self.combine_balance_strategies( ankle_control, hip_control, com_control ) } # Calculate stability metrics stability_metrics = self.calculate_stability_metrics( zmp, current_com, left_foot_pos, right_foot_pos ) return { 'balance_commands': balance_commands, 'stability_metrics': stability_metrics, 'desired_zmp': desired_zmp, 'current_zmp': zmp[:2], 'zmp_error': zmp_error }"
 },
 {
  "chapter": "Week 12",
  "week": 12,
  "title": "Humanoid Robot Development: Kinematics, Dynamics, and Control",
  "heading": "Center of Mass and Zero Moment Point Control",
  "url": "/docs/week12/humanoid-development",
  "text": "left_foot_pos, right_foot_pos ) return { 'balance_commands': balance_commands, 'stability_metrics': stability_metrics, 'desired_zmp': desired_zmp, 'current_zmp': zmp[:2], 'zmp_error': zmp_error } def calculate_zmp(self, com_pos: np.ndarray, com_vel: np.ndarray, com_acc: np.ndarray) -> np.ndarray: \"\"\"Calculate Zero Moment Point from CoM state\"\"\" # ZMP = CoM_xy - (CoM_z / g) * CoM_vel_xy - (CoM_z / g^2) * CoM_acc_xy g = self.gravity zmp_x = com_pos[0] - (com_pos[2] / g) * com_vel[0] - (com_pos[2] / g**2) * com_acc[0] zmp_y = com_pos[1] - (com_pos[2] / g) * com_vel[1] - (com_pos[2] / g**2) * com_acc[1] return np.array([zmp_x, zmp_y, 0.0]) def calculate_desired_zmp(self, robot_state: Dict, dt: float) -> np.ndarray: \"\"\"Calculate desired ZMP based on gait phase and stability requirements\"\"\" # For standing: target center of support polygon if self.current_support_state == 'double': # Calculate midpoint between feet left_foot = robot_state.get('left_foot_position', np.array([0.0, 0.1, 0.0])) right_foot = robot_state.get('right_foot_position', np.array([0.0, -0.1, 0.0])) center_x = (left_foot[0] + right_foot[0]) / 2.0 center_y = (left_foot[1] + right_foot[1]) / 2.0"
 },
 {
  "chapter": "Week 12",
  "week": 12,
  "title": "Humanoid Robot Development: Kinematics, Dynamics, and Control",
  "heading": "Center of Mass and Zero Moment Point Control",
  "url": "/docs/week12/humanoid-development",
  "text": "0.1, 0.0])) right_foot = robot_state.get('right_foot_position', np.array([0.0, -0.1, 0.0])) center_x = (left_foot[0] + right_foot[0]) / 2.0 center_y = (left_foot[1] + right_foot[1]) / 2.0 # Add small offset for dynamic balance desired_zmp = np.array([center_x, center_y]) elif self.current_support_state == 'left': # Single support on left foot left_foot = robot_state.get('left_foot_position', np.array([0.0, 0.1, 0.0])) desired_zmp = np.array([left_foot[0], left_foot[1]]) elif self.current_support_state == 'right': # Single support on right foot right_foot = robot_state.get('right_foot_position', np.array([0.0, -0.1, 0.0])) desired_zmp = np.array([right_foot[0], right_foot[1]]) else: # Default: center of robot desired_zmp = np.array([0.0, 0.0]) return desired_zmp def ankle_strategy(self, zmp_error: np.ndarray, com_pos: np.ndarray) -> np.ndarray: \"\"\"Ankle strategy for balance control\"\"\" # Small ankle adjustments for fine balance control ankle_command = zmp_error * self.ankle_strategy_gain # Limit ankle command to reasonable values ankle_command = np.clip(ankle_command, -0.1, 0.1)  # Limited to 10 degrees return ankle_command"
 },
 {
  "chapter": "Week 12",
  "week": 12,
  "title": "Humanoid Robot Development: Kinematics, Dynamics, and Control",
  "heading": "Center of Mass and Zero Moment Point Control",
  "url": "/docs/week12/humanoid-development",
  "text": "control ankle_command = zmp_error * self.ankle_strategy_gain # Limit ankle command to reasonable values ankle_command = np.clip(ankle_command, -0.1, 0.1)  # Limited to 10 degrees return ankle_command def hip_strategy(self, com_error: np.ndarray, com_vel: np.ndarray) -> np.ndarray: \"\"\"Hip strategy for balance control\"\"\" # Hip adjustments for larger balance corrections hip_command = (com_error * self.hip_strategy_gain + com_vel[:2] * 0.5)  # Include velocity damping # Limit hip command to reasonable values hip_command = np.clip(hip_command, -0.3, 0.3)  # Limited to 30 degrees return hip_command def com_admittance_control(self, com_error: np.ndarray, com_vel: np.ndarray) -> np.ndarray: \"\"\"Center of mass admittance control for balance\"\"\" # Move CoM to track desired position com_command = com_error * self.com_admittance_gain # Include velocity feedback for damping com_command -= com_vel[:2] * 0.1 # Limit CoM command com_command = np.clip(com_command, -0.05, 0.05)  # Limited CoM movement return com_command"
 },
 {
  "chapter": "Week 12",
  "week": 12,
  "title": "Humanoid Robot Development: Kinematics, Dynamics, and Control",
  "heading": "Center of Mass and Zero Moment Point Control",
  "url": "/docs/week12/humanoid-development",
  "text": "# Include velocity feedback for damping com_command -= com_vel[:2] * 0.1 # Limit CoM command com_command = np.clip(com_command, -0.05, 0.05)  # Limited CoM movement return com_command def combine_balance_strategies(self, ankle_cmd: np.ndarray, hip_cmd: np.ndarray, com_cmd: np.ndarray) -> np.ndarray: \"\"\"Combine different balance strategies\"\"\" # Weight different strategies based on error magnitude total_error = np.linalg.norm(ankle_cmd) + np.linalg.norm(hip_cmd) if total_error < 0.05:  # Small errors # Use ankle strategy primarily weights = [0.8, 0.1, 0.1]  # ankle, hip, com elif total_error < 0.15:  # Medium errors # Use ankle and hip strategies weights = [0.5, 0.4, 0.1]  # ankle, hip, com else:  # Large errors # Use all strategies with emphasis on hip weights = [0.2, 0.6, 0.2]  # ankle, hip, com combined = (weights[0] * ankle_cmd + weights[1] * hip_cmd + weights[2] * com_cmd) return combined"
 },
 {
  "chapter": "Week 12",
  "week": 12,
  "title": "Humanoid Robot Development: Kinematics, Dynamics, and Control",
  "heading": "Center of Mass and Zero Moment Point Control",
  "url": "/docs/week12/humanoid-development",
  "text": "# Large errors # Use all strategies with emphasis on hip weights = [0.2, 0.6, 0.2]  # ankle, hip, com combined = (weights[0] * ankle_cmd + weights[1] * hip_cmd + weights[2] * com_cmd) return combined def determine_support_state(self, left_contact: bool, right_contact: bool) -> str: \"\"\"Determine current support state\"\"\" if left_contact and right_contact: return 'double' elif left_contact and not right_contact: return 'left' elif not left_contact and right_contact: return 'right' else: return 'none'  # No contact (flying phase during walking) def calculate_stability_metrics(self, zmp: np.ndarray, com_pos: np.ndarray, left_foot_pos: np.ndarray, right_foot_pos: np.ndarray) -> Dict: \"\"\"Calculate various stability metrics\"\"\" # Calculate distance from ZMP to support polygon edge zmp_x, zmp_y = zmp[0], zmp[1] # Define support polygon boundaries min_x = min(left_foot_pos[0], right_foot_pos[0]) - 0.1 max_x = max(left_foot_pos[0], right_foot_pos[0]) + 0.1 min_y = min(left_foot_pos[1], right_foot_pos[1]) - 0.1 max_y = max(left_foot_pos[1], right_foot_pos[1]) + 0.1"
 },
 {
  "chapter": "Week 12",
  "week": 12,
  "title": "Humanoid Robot Development: Kinematics, Dynamics, and Control",
  "heading": "Center of Mass and Zero Moment Point Control",
  "url": "/docs/week12/humanoid-development",
  "text": "right_foot_pos[0]) - 0.1 max_x = max(left_foot_pos[0], right_foot_pos[0]) + 0.1 min_y = min(left_foot_pos[1], right_foot_pos[1]) - 0.1 max_y = max(left_foot_pos[1], right_foot_pos[1]) + 0.1 # Calculate margins to edges margin_x = min(zmp_x - min_x, max_x - zmp_x) margin_y = min(zmp_y - min_y, max_y - zmp_y) margin_min = min(margin_x, margin_y) # Calculate distance from CoM to ZMP com_zmp_distance = np.linalg.norm(com_pos[:2] - zmp[:2]) # Calculate capture point (point where robot needs to step to stop) # CoM velocity tracked by the controller, updated from robot state com_velocity = self.com_velocity capture_point = self.calculate_capture_point(com_pos[:2], com_velocity[:2]) return { 'zmp_margin': margin_min, 'com_zmp_distance': com_zmp_distance, 'capture_point': capture_point, 'is_stable': margin_min > 0.05,  # 5cm stability margin 'stability_index': max(0.0, margin_min / 0.2),  # Normalize to [0,1] 'support_polygon_area': (max_x - min_x) * (max_y - min_y) }"
 },
 {
  "chapter": "Week 12",
  "week": 12,
  "title": "Humanoid Robot Development: Kinematics, Dynamics, and Control",
  "heading": "Center of Mass and Zero Moment Point Control",
  "url": "/docs/week12/humanoid-development",
  "text": "capture_point, 'is_stable': margin_min > 0.05,  # 5cm stability margin 'stability_index': max(0.0, margin_min / 0.2),  # Normalize to [0,1] 'support_polygon_area': (max_x - min_x) * (max_y - min_y) } def calculate_capture_point(self, com_pos: np.ndarray, com_vel: np.ndarray) -> np.ndarray: \"\"\"Calculate capture point for balance control\"\"\" # Capture point = CoM + CoM_velocity * sqrt(CoM_height / gravity) omega = math.sqrt(self.com_height / self.gravity) capture_point = com_pos + com_vel / omega return capture_point"
 },
 {
  "chapter": "Week 12",
  "week": 12,
  "title": "Humanoid Robot Development: Kinematics, Dynamics, and Control",
  "heading": "Humanoid Hand Control and Grasping",
  "url": "/docs/week12/humanoid-development",
  "text": "class HumanoidHandController: \"\"\"Controller for humanoid hand manipulation and grasping\"\"\" def __init__(self): # Hand structure parameters self.thumb_joints = 4  # 4 DOF thumb self.finger_joints = 3  # 3 DOF per finger (excluding thumb) self.num_fingers = 4  # 4 fingers (excluding thumb) self.total_hand_dof = self.thumb_joints + self.finger_joints * self.num_fingers  # 16 DOF # Grasp types and configurations self.grasp_configs = { 'power': { 'description': 'Strong grip using all fingers', 'joint_angles': [1.0, 1.0, 1.0, 1.0,  # thumb 1.0, 1.0, 1.0,  # index 1.0, 1.0, 1.0,  # middle 1.0, 1.0, 1.0,  # ring 1.0, 1.0, 1.0]  # little }, 'precision': { 'description': 'Fine manipulation with thumb and index finger', 'joint_angles': [0.5, 0.5, 0.0, 0.0,  # thumb (positioned for precision) 0.5, 0.5, 0.5,  # index (partially closed) 0.0, 0.0, 0.0,  # middle (open) 0.0, 0.0, 0.0,  # ring (open) 0.0, 0.0, 0.0]  # little (open) }, 'tripod': { 'description': 'Three-finger precision grasp', 'joint_angles': [0.3, 0.3, 0.0, 0.0,  # thumb 0.6, 0.6, 0.6,  # index 0.6, 0.6, 0.6,  # middle 0.2, 0.2, 0.2,  # ring (slightly closed) 0.2, 0.2, 0.2]  # little (slightly closed) } }"
 },
 {
  "chapter": "Week 12",
  "week": 12,
  "title": "Humanoid Robot Development: Kinematics, Dynamics, and Control",
  "heading": "Humanoid Hand Control and Grasping",
  "url": "/docs/week12/humanoid-development",
  "text": "grasp', 'joint_angles': [0.3, 0.3, 0.0, 0.0,  # thumb 0.6, 0.6, 0.6,  # index 0.6, 0.6, 0.6,  # middle 0.2, 0.2, 0.2,  # ring (slightly closed) 0.2, 0.2, 0.2]  # little (slightly closed) } } # Object properties for grasp planning self.object_properties = { 'cylindrical': { 'grasp_types': ['power', 'cylindrical'], 'preferred_orientation': [0, 0, 1]  # Upward orientation }, 'rectangular': { 'grasp_types': ['tripod', 'power'], 'preferred_orientation': [0, 1, 0]  # Horizontal orientation }, 'spherical': { 'grasp_types': ['spherical', 'power'], 'preferred_orientation': [0, 0, 1]  # Any orientation acceptable } } def plan_grasp(self, object_info: Dict) -> Dict: \"\"\"Plan appropriate grasp for object\"\"\" object_type = object_info.get('type', 'unknown') object_size = object_info.get('size', [0.1, 0.1, 0.1])  # [width, height, depth] object_weight = object_info.get('weight', 0.5)  # kg # Determine appropriate grasp type based on object properties grasp_type = self.select_grasp_type(object_info) # Generate grasp configuration grasp_config = self.generate_grasp_configuration(grasp_type, object_info)"
 },
 {
  "chapter": "Week 12",
  "week": 12,
  "title": "Humanoid Robot Development: Kinematics, Dynamics, and Control",
  "heading": "Humanoid Hand Control and Grasping",
  "url": "/docs/week12/humanoid-development",
  "text": "grasp type based on object properties grasp_type = self.select_grasp_type(object_info) # Generate grasp configuration grasp_config = self.generate_grasp_configuration(grasp_type, object_info) # Calculate grasp approach trajectory approach_trajectory = self.calculate_approach_trajectory( object_info['position'], grasp_config ) return { 'grasp_type': grasp_type, 'grasp_configuration': grasp_config, 'approach_trajectory': approach_trajectory, 'success_probability': self.estimate_grasp_success(grasp_type, object_info) } def select_grasp_type(self, object_info: Dict) -> str: \"\"\"Select appropriate grasp type for object\"\"\" object_type = object_info.get('type', 'unknown') object_size = object_info.get('size', [0.1, 0.1, 0.1]) object_weight = object_info.get('weight', 0.5)"
 },
 {
  "chapter": "Week 12",
  "week": 12,
  "title": "Humanoid Robot Development: Kinematics, Dynamics, and Control",
  "heading": "Humanoid Hand Control and Grasping",
  "url": "/docs/week12/humanoid-development",
  "text": "\"\"\"Select appropriate grasp type for object\"\"\" object_type = object_info.get('type', 'unknown') object_size = object_info.get('size', [0.1, 0.1, 0.1]) object_weight = object_info.get('weight', 0.5) # Rule-based grasp selection if object_type in ['cylindrical', 'bottle', 'cup']: if object_weight < 0.5 and max(object_size) < 0.1:  # Light and small return 'precision' else: return 'power' elif object_type in ['rectangular', 'box', 'book']: if min(object_size) < 0.05:  # Thin object return 'tripod' else: return 'power' elif object_type in ['spherical', 'ball']: return 'spherical' else: # Unknown object type - use power grasp for safety return 'power' def generate_grasp_configuration(self, grasp_type: str, object_info: Dict) -> List[float]: \"\"\"Generate joint configuration for specific grasp type\"\"\" if grasp_type in self.grasp_configs: return self.grasp_configs[grasp_type]['joint_angles'] else: # Return default power grasp return self.grasp_configs['power']['joint_angles']"
 },
 {
  "chapter": "Week 12",
  "week": 12,
  "title": "Humanoid Robot Development: Kinematics, Dynamics, and Control",
  "heading": "Humanoid Hand Control and Grasping",
  "url": "/docs/week12/humanoid-development",
  "text": "specific grasp type\"\"\" if grasp_type in self.grasp_configs: return self.grasp_configs[grasp_type]['joint_angles'] else: # Return default power grasp return self.grasp_configs['power']['joint_angles'] def calculate_approach_trajectory(self, object_position: np.ndarray, grasp_config: List[float]) -> List[np.ndarray]: \"\"\"Calculate approach trajectory for grasping\"\"\" # Calculate approach position (above object) approach_offset = np.array([0.0, 0.0, 0.1])  # 10cm above object approach_position = object_position + approach_offset # Calculate pre-grasp position (away from object) pregrasp_offset = np.array([0.0, 0.0, -0.15])  # 15cm away pregrasp_position = object_position + pregrasp_offset # Generate trajectory points trajectory = [ pregrasp_position,  # Pre-grasp position approach_position,  # Approach position object_position     # Final grasp position ] return trajectory def execute_grasp(self, grasp_plan: Dict) -> bool: \"\"\"Execute the planned grasp\"\"\" try: # Move to pre-grasp position self.move_hand_to_position(grasp_plan['approach_trajectory'][0]) # Move to approach position self.move_hand_to_position(grasp_plan['approach_trajectory'][1])"
 },
 {
  "chapter": "Week 12",
  "week": 12,
  "title": "Humanoid Robot Development: Kinematics, Dynamics, and Control",
  "heading": "Humanoid Hand Control and Grasping",
  "url": "/docs/week12/humanoid-development",
  "text": "try: # Move to pre-grasp position self.move_hand_to_position(grasp_plan['approach_trajectory'][0]) # Move to approach position self.move_hand_to_position(grasp_plan['approach_trajectory'][1]) # Move to final grasp position self.move_hand_to_position(grasp_plan['approach_trajectory'][2]) # Execute grasp configuration self.set_hand_configuration(grasp_plan['grasp_configuration']) # Close fingers self.close_fingers() # Verify grasp success grasp_successful = self.verify_grasp_success() return grasp_successful except Exception as e: print(f\"Error executing grasp: {e}\") return False def move_hand_to_position(self, position: np.ndarray): \"\"\"Move hand to specified position using inverse kinematics\"\"\" # This would use arm inverse kinematics to position the hand # For now, we'll simulate the movement print(f\"Moving hand to position: {position}\") def set_hand_configuration(self, joint_angles: List[float]): \"\"\"Set hand joint configuration\"\"\" print(f\"Setting hand configuration: {joint_angles}\") def close_fingers(self): \"\"\"Close fingers for grasping\"\"\" print(\"Closing fingers for grasp\")"
 },
 {
  "chapter": "Week 12",
  "week": 12,
  "title": "Humanoid Robot Development: Kinematics, Dynamics, and Control",
  "heading": "Humanoid Hand Control and Grasping",
  "url": "/docs/week12/humanoid-development",
  "text": "List[float]): \"\"\"Set hand joint configuration\"\"\" print(f\"Setting hand configuration: {joint_angles}\") def close_fingers(self): \"\"\"Close fingers for grasping\"\"\" print(\"Closing fingers for grasp\") def verify_grasp_success(self) -> bool: \"\"\"Verify if grasp was successful using tactile sensors\"\"\" # In a real system, this would check tactile sensor readings # For simulation, return random success return random.random() > 0.2  # 80% success rate def estimate_grasp_success(self, grasp_type: str, object_info: Dict) -> float: \"\"\"Estimate probability of successful grasp\"\"\" object_type = object_info.get('type', 'unknown') object_weight = object_info.get('weight', 0.5) object_surface = object_info.get('surface', 'normal')  # smooth, rough, slippery # Base success probability base_prob = 0.8 # Adjust for object weight if object_weight > 1.0:  # Heavy object base_prob -= 0.2 elif object_weight < 0.1:  # Very light object base_prob -= 0.1 # Adjust for surface properties if object_surface == 'slippery': base_prob -= 0.3 elif object_surface == 'rough': base_prob += 0.1"
 },
 {
  "chapter": "Week 12",
  "week": 12,
  "title": "Humanoid Robot Development: Kinematics, Dynamics, and Control",
  "heading": "Humanoid Hand Control and Grasping",
  "url": "/docs/week12/humanoid-development",
  "text": "0.2 elif object_weight < 0.1:  # Very light object base_prob -= 0.1 # Adjust for surface properties if object_surface == 'slippery': base_prob -= 0.3 elif object_surface == 'rough': base_prob += 0.1 # Adjust for grasp type appropriateness if grasp_type == 'precision' and object_weight > 0.5: base_prob -= 0.2  # Precision grasp not suitable for heavy objects return max(0.1, min(1.0, base_prob))  # Clamp between 0.1 and 1.0 class ManipulationController: \"\"\"High-level manipulation controller for humanoid robots\"\"\" def __init__(self): self.left_hand = HumanoidHandController() self.right_hand = HumanoidHandController() self.arm_controller = ArmController() self.grasp_planner = GraspPlanner() self.trajectory_generator = TrajectoryGenerator() def pick_object(self, object_info: Dict, hand: str = 'right') -> bool: \"\"\"Pick up an object using specified hand\"\"\" if hand not in ['left', 'right']: raise ValueError(\"Hand must be 'left' or 'right'\") hand_controller = self.left_hand if hand == 'left' else self.right_hand # Plan grasp grasp_plan = hand_controller.plan_grasp(object_info)"
 },
 {
  "chapter": "Week 12",
  "week": 12,
  "title": "Humanoid Robot Development: Kinematics, Dynamics, and Control",
  "heading": "Humanoid Hand Control and Grasping",
  "url": "/docs/week12/humanoid-development",
  "text": "'right']: raise ValueError(\"Hand must be 'left' or 'right'\") hand_controller = self.left_hand if hand == 'left' else self.right_hand # Plan grasp grasp_plan = hand_controller.plan_grasp(object_info) # Check if grasp is feasible if grasp_plan['success_probability'] < 0.5: print(f\"Grasp not feasible: {grasp_plan['success_probability']:.2f}\") return False # Execute grasp success = hand_controller.execute_grasp(grasp_plan) return success def place_object(self, object_position: np.ndarray, placement_surface: str, hand: str = 'right') -> bool: \"\"\"Place object at specified position\"\"\" if hand not in ['left', 'right']: raise ValueError(\"Hand must be 'left' or 'right'\") hand_controller = self.left_hand if hand == 'left' else self.right_hand # Calculate placement trajectory approach_pos = object_position + np.array([0.0, 0.0, 0.05])  # 5cm above placement retract_pos = object_position + np.array([0.0, 0.0, 0.15])  # 15cm above placement # Execute placement try: # Move to approach position hand_controller.move_hand_to_position(approach_pos) # Move to placement position hand_controller.move_hand_to_position(object_position) # Open fingers to release object self.open_fingers(hand)"
 },
 {
  "chapter": "Week 12",
  "week": 12,
  "title": "Humanoid Robot Development: Kinematics, Dynamics, and Control",
  "heading": "Humanoid Hand Control and Grasping",
  "url": "/docs/week12/humanoid-development",
  "text": "hand_controller.move_hand_to_position(approach_pos) # Move to placement position hand_controller.move_hand_to_position(object_position) # Open fingers to release object self.open_fingers(hand) # Retract hand hand_controller.move_hand_to_position(retract_pos) return True except Exception as e: print(f\"Error placing object: {e}\") return False def open_fingers(self, hand: str): \"\"\"Open fingers to release object\"\"\" if hand == 'left': # Open left hand fingers pass else: # Open right hand fingers pass def manipulate_object(self, manipulation_task: Dict) -> bool: \"\"\"Perform complex manipulation task\"\"\" task_type = manipulation_task.get('type', 'unknown') object_info = manipulation_task.get('object', {}) target_position = manipulation_task.get('target_position', np.zeros(3)) if task_type == 'pick_and_place': # Pick object with one hand hand = manipulation_task.get('hand', 'right') pick_success = self.pick_object(object_info, hand) if not pick_success: return False # Place object at target position place_success = self.place_object(target_position, 'surface', hand) return place_success"
 },
 {
  "chapter": "Week 12",
  "week": 12,
  "title": "Humanoid Robot Development: Kinematics, Dynamics, and Control",
  "heading": "Humanoid Hand Control and Grasping",
  "url": "/docs/week12/humanoid-development",
  "text": "= self.pick_object(object_info, hand) if not pick_success: return False # Place object at target position place_success = self.place_object(target_position, 'surface', hand) return place_success elif task_type == 'pour': # Pick container hand = manipulation_task.get('hand', 'right') container_info = manipulation_task.get('container', {}) pick_success = self.pick_object(container_info, hand) if not pick_success: return False # Pour action - tilt container pour_trajectory = self.calculate_pour_trajectory( container_info['position'], target_position ) for position in pour_trajectory: self.move_hand_to_position(hand, position) # Return to upright position return True elif task_type == 'assembly': # Complex multi-step manipulation return self.perform_assembly(manipulation_task) else: print(f\"Unknown manipulation task: {task_type}\") return False def calculate_pour_trajectory(self, container_pos: np.ndarray, target_pos: np.ndarray) -> List[np.ndarray]: \"\"\"Calculate trajectory for pouring action\"\"\" # Calculate intermediate positions for pouring # This would involve tilting the container gradually trajectory = [] pour_steps = 10"
 },
 {
  "chapter": "Week 12",
  "week": 12,
  "title": "Humanoid Robot Development: Kinematics, Dynamics, and Control",
  "heading": "Humanoid Hand Control and Grasping",
  "url": "/docs/week12/humanoid-development",
  "text": "-> List[np.ndarray]: \"\"\"Calculate trajectory for pouring action\"\"\" # Calculate intermediate positions for pouring # This would involve tilting the container gradually trajectory = [] pour_steps = 10 for i in range(pour_steps): # Gradually tilt container tilt_angle = i * (np.pi/4) / pour_steps  # Tilt to 45 degrees position = container_pos.copy() position[2] += 0.05 * i / pour_steps  # Raise slightly during pour trajectory.append(position) # Return to original position trajectory.append(container_pos) return trajectory def perform_assembly(self, task_info: Dict) -> bool: \"\"\"Perform assembly task with multiple objects\"\"\" # Complex task involving multiple objects and precise manipulation # This would use a task and motion planner objects = task_info.get('objects', []) assembly_steps = task_info.get('steps', []) for step in assembly_steps: # Execute each assembly step step_type = step['type'] object_ids = step['objects']"
 },
 {
  "chapter": "Week 12",
  "week": 12,
  "title": "Humanoid Robot Development: Kinematics, Dynamics, and Control",
  "heading": "Humanoid Hand Control and Grasping",
  "url": "/docs/week12/humanoid-development",
  "text": "objects = task_info.get('objects', []) assembly_steps = task_info.get('steps', []) for step in assembly_steps: # Execute each assembly step step_type = step['type'] object_ids = step['objects'] if step_type == 'align': # Align objects for assembly self.align_objects([objects[i] for i in object_ids]) elif step_type == 'connect': # Connect aligned objects self.connect_objects([objects[i] for i in object_ids]) elif step_type == 'verify': # Verify assembly success if not self.verify_assembly_step(step): return False return True def align_objects(self, objects: List[Dict]): \"\"\"Align objects for assembly\"\"\" print(f\"Aligning {len(objects)} objects for assembly\") def connect_objects(self, objects: List[Dict]): \"\"\"Connect aligned objects\"\"\" print(f\"Connecting {len(objects)} objects\") def verify_assembly_step(self, step: Dict) -> bool: \"\"\"Verify that assembly step was successful\"\"\" # In practice, this would use vision or force feedback return True  # For simulation"
 },
 {
  "chapter": "Week 12",
  "week": 12,
  "title": "Humanoid Robot Development: Kinematics, Dynamics, and Control",
  "heading": "Social Interaction Framework",
  "url": "/docs/week12/humanoid-development",
  "text": "class SocialInteractionFramework: \"\"\"Framework for natural human-robot interaction\"\"\" def __init__(self): self.social_behavior_engine = SocialBehaviorEngine() self.gesture_generator = GestureGenerator() self.expression_controller = ExpressionController() self.voice_interaction = VoiceInteractionSystem() def engage_with_human(self, human_info: Dict, interaction_type: str) -> bool: \"\"\"Engage with human using appropriate social behaviors\"\"\" # Determine appropriate interaction based on context context = self.analyze_interaction_context(human_info, interaction_type) # Generate appropriate social response social_response = self.social_behavior_engine.generate_response( human_info, context ) # Execute multimodal response self.execute_multimodal_response(social_response) return True def analyze_interaction_context(self, human_info: Dict, interaction_type: str) -> Dict: \"\"\"Analyze context for appropriate interaction\"\"\" return { 'proximity': self.calculate_proximity(human_info), 'attention': self.estimate_attention(human_info), 'emotion': self.estimate_emotion(human_info), 'cultural_context': self.estimate_cultural_context(human_info), 'task_context': interaction_type }"
 },
 {
  "chapter": "Week 12",
  "week": 12,
  "title": "Humanoid Robot Development: Kinematics, Dynamics, and Control",
  "heading": "Social Interaction Framework",
  "url": "/docs/week12/humanoid-development",
  "text": "'attention': self.estimate_attention(human_info), 'emotion': self.estimate_emotion(human_info), 'cultural_context': self.estimate_cultural_context(human_info), 'task_context': interaction_type } def calculate_proximity(self, human_info: Dict) -> str: \"\"\"Calculate proximity level for interaction\"\"\" distance = human_info.get('distance', 2.0) if distance < 0.5: return 'intimate' elif distance < 1.2: return 'personal' elif distance < 3.6: return 'social' else: return 'public' def estimate_attention(self, human_info: Dict) -> float: \"\"\"Estimate how much attention the human is paying to the robot. Default of 0.8 (80%) until a gaze-tracking or pose-estimation model is connected — replace with a real measurement. \"\"\" return 0.8 def estimate_emotion(self, human_info: Dict) -> str: \"\"\"Estimate human emotion from facial expressions, voice, etc. Default of 'neutral' until an emotion-recognition model is connected — replace with a real measurement. \"\"\" return 'neutral' def estimate_cultural_context(self, human_info: Dict) -> str: \"\"\"Estimate cultural context for appropriate interaction style."
 },
 {
  "chapter": "Week 12",
  "week": 12,
  "title": "Humanoid Robot Development: Kinematics, Dynamics, and Control",
  "heading": "Social Interaction Framework",
  "url": "/docs/week12/humanoid-development",
  "text": "is connected — replace with a real measurement. \"\"\" return 'neutral' def estimate_cultural_context(self, human_info: Dict) -> str: \"\"\"Estimate cultural context for appropriate interaction style. Default of 'universal' (universal social norms) until interaction history is analysed — replace with a real measurement. \"\"\" return 'universal' def execute_multimodal_response(self, response: Dict): \"\"\"Execute multimodal social response\"\"\" # Execute facial expression if 'expression' in response: self.expression_controller.set_expression(response['expression']) # Execute gesture if 'gesture' in response: self.gesture_generator.execute_gesture(response['gesture']) # Execute speech if 'speech' in response: self.voice_interaction.speak(response['speech']) # Execute movement if 'movement' in response: self.execute_movement(response['movement']) def execute_movement(self, movement: Dict): \"\"\"Execute appropriate movement for social interaction\"\"\" # This would move the robot appropriately print(f\"Executing social movement: {movement}\") class SocialBehaviorEngine: \"\"\"Engine for generating appropriate social behaviors\"\"\" def __init__(self): self.social_rules = self.load_social_rules()"
 },
 {
  "chapter": "Week 12",
  "week": 12,
  "title": "Humanoid Robot Development: Kinematics, Dynamics, and Control",
  "heading": "Social Interaction Framework",
  "url": "/docs/week12/humanoid-development",
  "text": "print(f\"Executing social movement: {movement}\") class SocialBehaviorEngine: \"\"\"Engine for generating appropriate social behaviors\"\"\" def __init__(self): self.social_rules = self.load_social_rules() def load_social_rules(self) -> Dict: \"\"\"Load social interaction rules\"\"\" return { 'greetings': { 'first_encounter': { 'greeting_type': 'formal', 'approach_distance': 1.0, 'duration': 3.0, 'gestures': ['wave', 'nod'], 'expressions': ['smile'] }, 'returning_encounter': { 'greeting_type': 'informal', 'approach_distance': 0.8, 'duration': 2.0, 'gestures': ['wave'], 'expressions': ['happy'] } }, 'conversations': { 'attentive_listening': { 'head_tilt': 5.0, 'eye_contact_duration': 3.0, 'gesture_frequency': 0.2, 'response_time': 1.0 }, 'active_participation': { 'head_nodding': True, 'back_channeling': True, 'gesture_sync': True } }, 'cultural_adaptations': { 'western': { 'eye_contact': True, 'handshake': True, 'personal_space': 1.0 }, 'eastern': { 'bow_angle': 15.0, 'eye_contact': False, 'personal_space': 1.2 } } }"
 },
 {
  "chapter": "Week 12",
  "week": 12,
  "title": "Humanoid Robot Development: Kinematics, Dynamics, and Control",
  "heading": "Social Interaction Framework",
  "url": "/docs/week12/humanoid-development",
  "text": "True } }, 'cultural_adaptations': { 'western': { 'eye_contact': True, 'handshake': True, 'personal_space': 1.0 }, 'eastern': { 'bow_angle': 15.0, 'eye_contact': False, 'personal_space': 1.2 } } } def generate_response(self, human_info: Dict, context: Dict) -> Dict: \"\"\"Generate appropriate social response based on context\"\"\" proximity = context['proximity'] attention = context['attention'] emotion = context['emotion'] cultural_context = context['cultural_context'] task_context = context['task_context'] response = {}"
 },
 {
  "chapter": "Week 12",
  "week": 12,
  "title": "Humanoid Robot Development: Kinematics, Dynamics, and Control",
  "heading": "Social Interaction Framework",
  "url": "/docs/week12/humanoid-development",
  "text": "proximity = context['proximity'] attention = context['attention'] emotion = context['emotion'] cultural_context = context['cultural_context'] task_context = context['task_context'] response = {} if proximity == 'intimate' and attention > 0.7: # Direct engagement with high attention if emotion == 'happy': response.update({ 'expression': 'joyful', 'gesture': 'enthusiastic_wave', 'speech': 'Hello! You seem to be in a great mood!', 'movement': {'type': 'lean_forward', 'amount': 0.1} }) elif emotion == 'sad': response.update({ 'expression': 'concerned', 'gesture': 'comforting_gesture', 'speech': 'Are you okay? I\\'m here if you need assistance.', 'movement': {'type': 'move_closer', 'distance': 0.3} }) else: response.update({ 'expression': 'attentive', 'gesture': 'open_posture', 'speech': 'Hello! How can I assist you today?', 'movement': {'type': 'maintain_distance', 'distance': 0.8} }) elif proximity == 'personal': # Appropriate for personal space response.update({ 'expression': 'friendly', 'gesture': 'wave', 'speech': 'Hi there! How can I help you?', 'movement': {'type': 'stand_still'} })"
 },
 {
  "chapter": "Week 12",
  "week": 12,
  "title": "Humanoid Robot Development: Kinematics, Dynamics, and Control",
  "heading": "Social Interaction Framework",
  "url": "/docs/week12/humanoid-development",
  "text": "== 'personal': # Appropriate for personal space response.update({ 'expression': 'friendly', 'gesture': 'wave', 'speech': 'Hi there! How can I help you?', 'movement': {'type': 'stand_still'} }) elif proximity == 'social': # Social distance interaction response.update({ 'expression': 'polite', 'gesture': 'nod', 'speech': 'Good day! I\\'m ready to assist.', 'movement': {'type': 'approach', 'distance': 1.0} }) else:  # Public distance response.update({ 'expression': 'neutral', 'gesture': 'acknowledge', 'speech': 'Hello from over here!', 'movement': {'type': 'no_approach'} }) # Cultural adaptation cultural_rules = self.social_rules['cultural_adaptations'].get(cultural_context, {}) if cultural_rules: response.update(self.adapt_to_culture(response, cultural_rules)) return response def adapt_to_culture(self, response: Dict, cultural_rules: Dict) -> Dict: \"\"\"Adapt response based on cultural context\"\"\" # Modify response based on cultural preferences if 'bow_angle' in cultural_rules: response['gesture'] = f'bow_{cultural_rules[\"bow_angle\"]}deg' if cultural_rules.get('eye_contact', True) == False: response['expression'] = response['expression'].replace('attentive', 'respectful') return response"
 },
 {
  "chapter": "Week 12",
  "week": 12,
  "title": "Humanoid Robot Development: Kinematics, Dynamics, and Control",
  "heading": "Social Interaction Framework",
  "url": "/docs/week12/humanoid-development",
  "text": "= f'bow_{cultural_rules[\"bow_angle\"]}deg' if cultural_rules.get('eye_contact', True) == False: response['expression'] = response['expression'].replace('attentive', 'respectful') return response class GestureGenerator: \"\"\"Generate appropriate gestures for social interaction\"\"\" def __init__(self): self.gesture_library = { 'greeting': { 'wave': self.generate_wave_gesture, 'nod': self.generate_nod_gesture, 'bow': self.generate_bow_gesture }, 'acknowledgment': { 'thumbs_up': self.generate_thumbs_up_gesture, 'pointing': self.generate_pointing_gesture }, 'attention': { 'attention_pose': self.generate_attention_pose, 'head_turn': self.generate_head_turn_gesture } } def execute_gesture(self, gesture_name: str): \"\"\"Execute specified gesture\"\"\" if '_' in gesture_name: base_gesture = gesture_name.split('_')[0] else: base_gesture = gesture_name"
 },
 {
  "chapter": "Week 12",
  "week": 12,
  "title": "Humanoid Robot Development: Kinematics, Dynamics, and Control",
  "heading": "Social Interaction Framework",
  "url": "/docs/week12/humanoid-development",
  "text": "} } def execute_gesture(self, gesture_name: str): \"\"\"Execute specified gesture\"\"\" if '_' in gesture_name: base_gesture = gesture_name.split('_')[0] else: base_gesture = gesture_name if base_gesture in self.gesture_library['greeting']: self.gesture_library['greeting'][base_gesture]() elif base_gesture in self.gesture_library['acknowledgment']: self.gesture_library['acknowledgment'][base_gesture]() elif base_gesture in self.gesture_library['attention']: self.gesture_library['attention'][base_gesture]() else: print(f\"Gesture not found: {gesture_name}\") def generate_wave_gesture(self): \"\"\"Generate waving gesture\"\"\" # This would animate the robot's arm/wrist joints print(\"Executing wave gesture\") def generate_nod_gesture(self): \"\"\"Generate nodding gesture\"\"\" # This would animate the robot's head joints print(\"Executing nod gesture\") def generate_bow_gesture(self): \"\"\"Generate bowing gesture\"\"\" # This would bend the robot's torso print(\"Executing bow gesture\") def generate_attention_pose(self): \"\"\"Generate attention-getting pose\"\"\" print(\"Executing attention pose\")"
 },
 {
  "chapter": "Week 12",
  "week": 12,
  "title": "Humanoid Robot Development: Kinematics, Dynamics, and Control",
  "heading": "Social Interaction Framework",
  "url": "/docs/week12/humanoid-development",
  "text": "bowing gesture\"\"\" # This would bend the robot's torso print(\"Executing bow gesture\") def generate_attention_pose(self): \"\"\"Generate attention-getting pose\"\"\" print(\"Executing attention pose\") class ExpressionController: \"\"\"Control robot facial expressions\"\"\" def __init__(self): self.expression_map = { 'neutral': [0.0, 0.0, 0.0, 0.0, 0.0],  # [eyes, brows, mouth, cheeks, jaw] 'happy': [0.5, 0.3, 0.8, 0.2, 0.0], 'sad': [0.2, -0.3, -0.5, 0.0, 0.0], 'surprised': [0.8, 0.6, 0.2, 0.0, 0.0], 'angry': [0.1, -0.5, -0.3, 0.0, 0.5], 'attentive': [0.7, 0.2, 0.1, 0.3, 0.0], 'joyful': [0.8, 0.4, 0.9, 0.6, 0.1], 'concerned': [0.4, -0.2, -0.2, 0.1, 0.0] } def set_expression(self, expression_name: str): \"\"\"Set robot facial expression\"\"\" if expression_name in self.expression_map: expression_values = self.expression_map[expression_name] print(f\"Setting expression: {expression_name} with values: {expression_values}\") # In practice, this would control facial servos or animated mesh else: print(f\"Expression not found: {expression_name}\")"
 },
 {
  "chapter": "Week 12",
  "week": 12,
  "title": "Humanoid Robot Development: Kinematics, Dynamics, and Control",
  "heading": "Social Interaction Framework",
  "url": "/docs/week12/humanoid-development",
  "text": "expression: {expression_name} with values: {expression_values}\") # In practice, this would control facial servos or animated mesh else: print(f\"Expression not found: {expression_name}\") class VoiceInteractionSystem: \"\"\"System for voice-based interaction\"\"\" def __init__(self): self.voice_settings = { 'pitch': 1.0, 'speed': 1.0, 'tone': 'friendly', 'volume': 0.7 } def speak(self, text: str): \"\"\"Speak text with appropriate voice settings\"\"\" print(f\"Robot says: {text}\") # In practice, this would use text-to-speech system def adjust_voice_for_emotion(self, emotion: str): \"\"\"Adjust voice parameters based on emotion context\"\"\" emotion_settings = { 'happy': {'pitch': 1.1, 'speed': 1.2, 'tone': 'enthusiastic'}, 'sad': {'pitch': 0.9, 'speed': 0.8, 'tone': 'empathetic'}, 'angry': {'pitch': 0.8, 'speed': 1.3, 'tone': 'firm'}, 'neutral': {'pitch': 1.0, 'speed': 1.0, 'tone': 'professional'} } if emotion in emotion_settings: settings = emotion_settings[emotion] self.voice_settings.update(settings) print(f\"Adjusted voice for {emotion} emotion: {settings}\")"
 },
 {
  "chapter": "Week 12",
  "week": 12,
  "title": "Humanoid Robot Development: Kinematics, Dynamics, and Control",
  "heading": "Hands-on Exercise",
  "url": "/docs/week12/humanoid-development",
  "text": "Create a complete humanoid interaction system: 1. Implement the kinematics system for a humanoid robot 2. Create a balance controller using ZMP principles 3. Design manipulation and grasping systems for humanoid hands 4. Build a social interaction framework 5. Integrate with perception systems for natural interaction 6. Test with human participants and evaluate interaction quality"
 },
 {
  "chapter": "Week 12",
  "week": 12,
  "title": "Humanoid Robot Development: Kinematics, Dynamics, and Control",
  "heading": "Review Questions",
  "url": "/docs/week12/humanoid-development",
  "text": "1. What are the key challenges in bipedal locomotion for humanoid robots? 2. How does the Zero Moment Point (ZMP) approach enable stable walking? 3. What factors influence grasp selection for robotic manipulation? 4. How do social interaction protocols improve human-robot acceptance?"
 },
 {
  "chapter": "Week 12",
  "week": 12,
  "title": "Humanoid Robot Development: Kinematics, Dynamics, and Control",
  "heading": "Check Your Understanding",
  "url": "/docs/week12/humanoid-development",
  "text": "<Quiz quizId=\"humanoid-development\" questions={HUMANOID_QUIZZES['humanoid-development'].questions} />"
 },
 {
  "chapter": "Week 12",
  "week": 12,
  "title": "Humanoid Robot Development: Kinematics, Dynamics, and Control",
  "heading": "Further Reading",
  "url": "/docs/week12/humanoid-development",
  "text": "- \"Humanoid Robotics: A Reference\" by Veloso - \"Robotics: Modelling, Planning and Control\" by Siciliano - \"Socially Embedded Interaction Robotics\" by Breazeal - \"Bipedal Walking: Modeling, Simulation, and Control\" by Kajita"
 },
 {
  "chapter": "Week 13",
  "week": 13,
  "title": "Conversational Robotics and Capstone Integration",
  "heading": "",
  "url": "/docs/week13/conversational-robotics",
  "text": "This chapter focuses on integrating conversational AI with robotic systems, bringing together all the components learned in previous weeks to create an AI-native humanoid robot capable of natural human interaction."
 },
 {
  "chapter": "Week 13",
  "week": 13,
  "title": "Conversational Robotics and Capstone Integration",
  "heading": "Learning Objectives",
  "url": "/docs/week13/conversational-robotics",
  "text": "By the end of this week, you will be able to: - Integrate GPT models with robotic systems for conversational AI - Implement speech recognition and natural language understanding for robotics - Design multimodal interaction systems combining speech, vision, and action - Create a complete capstone project: autonomous humanoid with conversational AI - Deploy and evaluate the integrated system"
 },
 {
  "chapter": "Week 13",
  "week": 13,
  "title": "Conversational Robotics and Capstone Integration",
  "heading": "Prerequisites",
  "url": "/docs/week13/conversational-robotics",
  "text": "- Understanding of all previous modules (Weeks 1-12) - Knowledge of AI-robot brains and VLA systems - Familiarity with sensor fusion and humanoid control - Understanding of NVIDIA Isaac platform and ROS 2 - Experience with multimodal interaction systems"
 },
 {
  "chapter": "Week 13",
  "week": 13,
  "title": "Conversational Robotics and Capstone Integration",
  "heading": "Introduction to Conversational Robotics",
  "url": "/docs/week13/conversational-robotics",
  "text": "Conversational robotics combines natural language processing, speech recognition, and robotic action execution to create robots that can engage in natural human-like conversations while performing physical tasks. This represents the convergence of: - **Natural Language Processing**: Understanding and generating human language - **Speech Recognition/Synthesis**: Converting speech to text and vice versa - **Robot Control**: Executing actions based on language commands - **Perception Systems**: Understanding context through vision and sensors"
 },
 {
  "chapter": "Week 13",
  "week": 13,
  "title": "Conversational Robotics and Capstone Integration",
  "heading": "Key Components of Conversational Robotics",
  "url": "/docs/week13/conversational-robotics",
  "text": "1. **Speech Recognition**: Converting human speech to text 2. **Natural Language Understanding**: Interpreting the meaning of commands 3. **Dialog Management**: Maintaining conversation context and flow 4. **Action Planning**: Converting language to robot actions 5. **Speech Synthesis**: Converting robot responses to speech 6. **Multimodal Integration**: Combining speech, vision, and action"
 },
 {
  "chapter": "Week 13",
  "week": 13,
  "title": "Conversational Robotics and Capstone Integration",
  "heading": "Advanced Speech Recognition Pipeline",
  "url": "/docs/week13/conversational-robotics",
  "text": "from typing import Dict, List, Optional from dataclasses import dataclass @dataclass class SpeechRecognitionResult: \"\"\"Result from speech recognition with confidence and context\"\"\" text: str confidence: float timestamp: float language: str = 'en-US' class AdvancedSpeechRecognizer: \"\"\"Advanced speech recognition system for conversational robotics\"\"\" def __init__(self, openai_api_key: str = None): self.recognizer = sr.Recognizer() self.microphone = sr.Microphone() # Adjust for ambient noise with self.microphone as source: self.recognizer.adjust_for_ambient_noise(source) # Initialize OpenAI if API key provided if openai_api_key: openai.api_key = openai_api_key self.use_llm_enhancement = True else: self.use_llm_enhancement = False # Speech recognition parameters self.energy_threshold = 4000 self.dynamic_energy_threshold = True self.pause_threshold = 0.8  # Seconds of silence before phrase is considered complete self.phrase_time_limit = 10.0  # Maximum seconds for a phrase # Wake word detection self.wake_words = ['robot', 'hey robot', 'hello robot', 'assistant'] self.is_listening = False # Recognition history for context self.recognition_history = []"
 },
 {
  "chapter": "Week 13",
  "week": 13,
  "title": "Conversational Robotics and Capstone Integration",
  "heading": "Advanced Speech Recognition Pipeline",
  "url": "/docs/week13/conversational-robotics",
  "text": "for a phrase # Wake word detection self.wake_words = ['robot', 'hey robot', 'hello robot', 'assistant'] self.is_listening = False # Recognition history for context self.recognition_history = [] def listen_for_wake_word(self, timeout: float = 10.0) -> bool: \"\"\"Listen for wake word to activate the robot\"\"\" try: with self.microphone as source: print(\"Listening for wake word...\") audio = self.recognizer.listen(source, timeout=timeout, phrase_time_limit=5.0) # Recognize speech text = self.recognizer.recognize_google(audio).lower() # Check for wake words for wake_word in self.wake_words: if wake_word in text: print(f\"Wake word detected: {wake_word}\") return True return False except sr.WaitTimeoutError: print(\"No wake word detected within timeout\") return False except sr.UnknownValueError: print(\"Could not understand audio\") return False except sr.RequestError as e: print(f\"Speech recognition error: {e}\") return False"
 },
 {
  "chapter": "Week 13",
  "week": 13,
  "title": "Conversational Robotics and Capstone Integration",
  "heading": "Advanced Speech Recognition Pipeline",
  "url": "/docs/week13/conversational-robotics",
  "text": "detected within timeout\") return False except sr.UnknownValueError: print(\"Could not understand audio\") return False except sr.RequestError as e: print(f\"Speech recognition error: {e}\") return False def listen_for_command(self, timeout: float = 10.0) -> Optional[SpeechRecognitionResult]: \"\"\"Listen for and recognize a command after wake word\"\"\" try: with self.microphone as source: print(\"Listening for command...\") audio = self.recognizer.listen(source, timeout=timeout, phrase_time_limit=self.phrase_time_limit) # Recognize speech text = self.recognizer.recognize_google(audio) confidence = 0.9  # Google's API doesn't return confidence, so we estimate # Enhance with LLM if available if self.use_llm_enhancement: enhanced_text = self.enhance_command_with_llm(text) result = SpeechRecognitionResult( text=enhanced_text, confidence=confidence, timestamp=time.time() ) else: result = SpeechRecognitionResult( text=text, confidence=confidence, timestamp=time.time() ) # Store in history self.recognition_history.append(result) return result"
 },
 {
  "chapter": "Week 13",
  "week": 13,
  "title": "Conversational Robotics and Capstone Integration",
  "heading": "Advanced Speech Recognition Pipeline",
  "url": "/docs/week13/conversational-robotics",
  "text": "timestamp=time.time() ) else: result = SpeechRecognitionResult( text=text, confidence=confidence, timestamp=time.time() ) # Store in history self.recognition_history.append(result) return result except sr.WaitTimeoutError: print(\"No command detected within timeout\") return None except sr.UnknownValueError: print(\"Could not understand command\") return None except sr.RequestError as e: print(f\"Speech recognition error: {e}\") return None def enhance_command_with_llm(self, raw_command: str) -> str: \"\"\"Use LLM to enhance and clarify natural language commands\"\"\" try: response = openai.ChatCompletion.create( model=\"gpt-3.5-turbo\", messages=[ { \"role\": \"system\", \"content\": \"You are a command clarifier for a robot. \" \"Clarify ambiguous natural language commands \" \"into more specific, actionable instructions. \" \"Preserve the user's intent while making the command more precise.\" }, { \"role\": \"user\", \"content\": f\"Clarify this command: '{raw_command}'. \" \"Return only the clarified command.\" } ], temperature=0.1, max_tokens=50 ) clarified_command = response.choices[0].message.content.strip() print(f\"Command enhanced: '{raw_command}' -> '{clarified_command}'\") return clarified_command"
 },
 {
  "chapter": "Week 13",
  "week": 13,
  "title": "Conversational Robotics and Capstone Integration",
  "heading": "Advanced Speech Recognition Pipeline",
  "url": "/docs/week13/conversational-robotics",
  "text": "} ], temperature=0.1, max_tokens=50 ) clarified_command = response.choices[0].message.content.strip() print(f\"Command enhanced: '{raw_command}' -> '{clarified_command}'\") return clarified_command except Exception as e: print(f\"LLM enhancement failed: {e}\") return raw_command  # Return original if LLM fails def get_contextual_command(self, command: str) -> Dict: \"\"\"Extract context and intent from command\"\"\" # Use rule-based parsing for demonstration # In practice, this would use more sophisticated NLP # Identify action verbs action_verbs = { 'move': ['go', 'move', 'walk', 'navigate', 'drive', 'approach', 'go to'], 'grasp': ['pick', 'grasp', 'grab', 'take', 'lift', 'catch'], 'place': ['put', 'place', 'set', 'drop', 'release', 'lay'], 'turn': ['turn', 'rotate', 'pivot', 'spin', 'left', 'right'], 'stop': ['stop', 'halt', 'pause', 'cease'], 'find': ['find', 'locate', 'search', 'look', 'identify'], 'greet': ['hello', 'hi', 'greetings', 'good morning', 'good afternoon'], 'follow': ['follow', 'track', 'accompany'] }"
 },
 {
  "chapter": "Week 13",
  "week": 13,
  "title": "Conversational Robotics and Capstone Integration",
  "heading": "Advanced Speech Recognition Pipeline",
  "url": "/docs/week13/conversational-robotics",
  "text": "'pause', 'cease'], 'find': ['find', 'locate', 'search', 'look', 'identify'], 'greet': ['hello', 'hi', 'greetings', 'good morning', 'good afternoon'], 'follow': ['follow', 'track', 'accompany'] } # Identify objects objects = [ 'person', 'chair', 'table', 'cup', 'bottle', 'box', 'door', 'window', 'plant', 'book', 'phone', 'laptop', 'kitchen', 'bedroom', 'living room', 'office', 'hallway' ] # Parse command command_lower = command.lower() # Extract action action = None for action_type, verbs in action_verbs.items(): for verb in verbs: if verb in command_lower: action = action_type break if action: break # Extract object detected_objects = [] for obj in objects: if obj in command_lower: detected_objects.append(obj) # Extract location locations = ['kitchen', 'bedroom', 'living room', 'office', 'hallway', 'door', 'window'] detected_locations = [loc for loc in locations if loc in command_lower] return { 'action': action, 'objects': detected_objects, 'locations': detected_locations, 'original_command': command, 'parsed_command': self.generate_parsed_command(action, detected_objects, detected_locations) }"
 },
 {
  "chapter": "Week 13",
  "week": 13,
  "title": "Conversational Robotics and Capstone Integration",
  "heading": "Advanced Speech Recognition Pipeline",
  "url": "/docs/week13/conversational-robotics",
  "text": "action, 'objects': detected_objects, 'locations': detected_locations, 'original_command': command, 'parsed_command': self.generate_parsed_command(action, detected_objects, detected_locations) } def generate_parsed_command(self, action: str, objects: List[str], locations: List[str]) -> Dict: \"\"\"Generate structured command from parsed elements\"\"\" command_structure = { 'action': action, 'target_objects': objects, 'target_location': locations[0] if locations else None, 'parameters': {} } # Add action-specific parameters if action == 'move': command_structure['parameters']['destination'] = locations[0] if locations else 'unknown' elif action == 'grasp': command_structure['parameters']['object'] = objects[0] if objects else 'unknown' elif action == 'greet': command_structure['parameters']['greeting_type'] = 'casual' return command_structure"
 },
 {
  "chapter": "Week 13",
  "week": 13,
  "title": "Conversational Robotics and Capstone Integration",
  "heading": "Natural Language Understanding with LLMs",
  "url": "/docs/week13/conversational-robotics",
  "text": "class NaturalLanguageUnderstanding: \"\"\"Advanced NLU using LLMs for cognitive planning\"\"\" def __init__(self, openai_api_key: str): openai.api_key = openai_api_key self.action_library = { 'navigation': { 'move_to': { 'description': 'Move robot to specified location', 'parameters': ['location', 'orientation'], 'ros_equivalent': 'nav2_msgs/MoveToPose' }, 'follow_route': { 'description': 'Follow a predefined route', 'parameters': ['waypoints'], 'ros_equivalent': 'nav_msgs/Path' }, 'explore_area': { 'description': 'Explore an area systematically', 'parameters': ['boundary'], 'ros_equivalent': 'custom_exploration_action' } }, 'manipulation': { 'pick_object': { 'description': 'Pick up an object', 'parameters': ['object_name', 'location'], 'ros_equivalent': 'manipulation_msgs/PickupObject' }, 'place_object': { 'description': 'Place object at location', 'parameters': ['object_name', 'location'], 'ros_equivalent': 'manipulation_msgs/PlaceObject' }, 'grasp_object': { 'description': 'Grasp an object', 'parameters': ['object_name', 'grasp_type'], 'ros_equivalent': 'control_msgs/GripperCommand' } }, 'perception': { 'detect_objects': { 'description': 'Detect objects in the environment', 'parameters': ['object_types'], 'ros_equivalent': 'vision_msgs/Detection2DArray' }, 'localize_robot': { 'description': 'Determine robot position', 'parameters': [], 'ros_equivalent': 'geometry_msgs/PoseWithCovarianceStamped' }, 'map_environment': { 'description': 'Create map of environment', 'parameters': [], 'ros_equivalent': 'nav_msgs/OccupancyGrid' } }, 'social_interaction': { 'greet_person': { 'description': 'Greet a person', 'parameters': ['person_id', 'greeting_type'], 'ros_equivalent': 'custom_greeting_action' }, 'follow_person': { 'description': 'Follow a person', 'parameters': ['person_id', 'following_distance'], 'ros_equivalent': 'custom_follow_action' }, 'answer_question': { 'description': 'Answer a question', 'parameters': ['question', 'context'], 'ros_equivalent': 'custom_dialog_action' } } }"
 },
 {
  "chapter": "Week 13",
  "week": 13,
  "title": "Conversational Robotics and Capstone Integration",
  "heading": "Natural Language Understanding with LLMs",
  "url": "/docs/week13/conversational-robotics",
  "text": "'ros_equivalent': 'custom_follow_action' }, 'answer_question': { 'description': 'Answer a question', 'parameters': ['question', 'context'], 'ros_equivalent': 'custom_dialog_action' } } } def understand_command(self, command: str, robot_capabilities: List[str]) -> Dict: \"\"\"Understand natural language command and generate action sequence\"\"\" try: # Create detailed prompt for cognitive planning prompt = f\"\"\" You are an AI assistant that translates natural language commands into sequences of robotic actions. The robot has these capabilities: {', '.join(robot_capabilities)} Given this command: \"{command}\" Please break it down into a sequence of specific robotic actions. Each action should be from the following categories: - Navigation: move_to, follow_route, explore_area - Manipulation: pick_object, place_object, grasp_object - Perception: detect_objects, localize_robot, map_environment - Social Interaction: greet_person, follow_person, answer_question"
 },
 {
  "chapter": "Week 13",
  "week": 13,
  "title": "Conversational Robotics and Capstone Integration",
  "heading": "Natural Language Understanding with LLMs",
  "url": "/docs/week13/conversational-robotics",
  "text": "explore_area - Manipulation: pick_object, place_object, grasp_object - Perception: detect_objects, localize_robot, map_environment - Social Interaction: greet_person, follow_person, answer_question Return the sequence as a JSON list of action dictionaries with format: {{ \"action\": \"action_name\", \"parameters\": {{\"param_name\": \"param_value\"}}, \"description\": \"Brief description of the action\", \"dependencies\": [\"list\", \"of\", \"required\", \"conditions\"], \"confidence\": 0.0-1.0 }} Be specific about locations, objects, and conditions. If the command is a question, return actions to gather information and answer. If the command is a request to perform a task, return actions to accomplish it. \"\"\" response = openai.ChatCompletion.create( model=\"gpt-4\", messages=[{\"role\": \"user\", \"content\": prompt}], temperature=0.1, max_tokens=800 ) # Parse the response response_text = response.choices[0].message.content.strip() # Extract JSON from response (in case it includes additional text) # Look for JSON array in response json_match = re.search(r'\\[(.*?)\\]', response_text, re.DOTALL) if json_match: json_str = '[' + json_match.group(1) + ']' action_sequence = json.loads(json_str)"
 },
 {
  "chapter": "Week 13",
  "week": 13,
  "title": "Conversational Robotics and Capstone Integration",
  "heading": "Natural Language Understanding with LLMs",
  "url": "/docs/week13/conversational-robotics",
  "text": "text) # Look for JSON array in response json_match = re.search(r'\\[(.*?)\\]', response_text, re.DOTALL) if json_match: json_str = '[' + json_match.group(1) + ']' action_sequence = json.loads(json_str) # Validate action sequence validated_sequence = self.validate_action_sequence(action_sequence) return { 'success': True, 'action_sequence': validated_sequence, 'original_command': command, 'confidence': self.calculate_overall_confidence(validated_sequence) } else: # If no JSON found, try to parse the whole response return self.parse_simple_response(response_text, command) except Exception as e: print(f\"Error in NLU: {e}\") return self.generate_fallback_plan(command) def validate_action_sequence(self, action_sequence: List[Dict]) -> List[Dict]: \"\"\"Validate that the action sequence is executable\"\"\" validated_sequence = [] for action in action_sequence: # Check if action is in library action_found = False for category, actions in self.action_library.items(): if action['action'] in actions: action_found = True break"
 },
 {
  "chapter": "Week 13",
  "week": 13,
  "title": "Conversational Robotics and Capstone Integration",
  "heading": "Natural Language Understanding with LLMs",
  "url": "/docs/week13/conversational-robotics",
  "text": "[] for action in action_sequence: # Check if action is in library action_found = False for category, actions in self.action_library.items(): if action['action'] in actions: action_found = True break if action_found: # Add default parameters if missing if 'parameters' not in action: action['parameters'] = {} if 'description' not in action: action['description'] = f\"Execute {action['action']}\" if 'dependencies' not in action: action['dependencies'] = [] if 'confidence' not in action: action['confidence'] = 0.8  # Default confidence validated_sequence.append(action) else: print(f\"Unknown action: {action['action']}\") return validated_sequence def calculate_overall_confidence(self, action_sequence: List[Dict]) -> float: \"\"\"Calculate overall confidence in action sequence\"\"\" if not action_sequence: return 0.0 total_confidence = sum(action.get('confidence', 0.8) for action in action_sequence) return total_confidence / len(action_sequence) def parse_simple_response(self, response: str, original_command: str) -> Dict: \"\"\"Parse simple response when JSON extraction fails\"\"\" # Fallback: simple keyword-based parsing command_lower = original_command.lower()"
 },
 {
  "chapter": "Week 13",
  "week": 13,
  "title": "Conversational Robotics and Capstone Integration",
  "heading": "Natural Language Understanding with LLMs",
  "url": "/docs/week13/conversational-robotics",
  "text": "response: str, original_command: str) -> Dict: \"\"\"Parse simple response when JSON extraction fails\"\"\" # Fallback: simple keyword-based parsing command_lower = original_command.lower() # Determine action based on keywords if any(word in command_lower for word in ['move', 'go', 'navigate', 'walk']): action_sequence = [{ 'action': 'move_to', 'parameters': {'location': 'default'}, 'description': f'Move to location based on command: {original_command}', 'dependencies': [], 'confidence': 0.6 }] elif any(word in command_lower for word in ['pick', 'grasp', 'take']): action_sequence = [{ 'action': 'pick_object', 'parameters': {'object_name': 'default_object'}, 'description': f'Pick up object based on command: {original_command}', 'dependencies': ['object_detected'], 'confidence': 0.5 }] elif any(word in command_lower for word in ['hello', 'hi', 'greet']): action_sequence = [{ 'action': 'greet_person', 'parameters': {'greeting_type': 'casual'}, 'description': f'Greet person based on command: {original_command}', 'dependencies': [], 'confidence': 0.9 }] else: # For questions or general commands action_sequence = [{ 'action': 'answer_question', 'parameters': {'question': original_command}, 'description': f'Process question/command: {original_command}', 'dependencies': [], 'confidence': 0.7 }]"
 },
 {
  "chapter": "Week 13",
  "week": 13,
  "title": "Conversational Robotics and Capstone Integration",
  "heading": "Natural Language Understanding with LLMs",
  "url": "/docs/week13/conversational-robotics",
  "text": "= [{ 'action': 'answer_question', 'parameters': {'question': original_command}, 'description': f'Process question/command: {original_command}', 'dependencies': [], 'confidence': 0.7 }] return { 'success': True, 'action_sequence': action_sequence, 'original_command': original_command, 'confidence': 0.7 } def generate_fallback_plan(self, command: str) -> Dict: \"\"\"Generate a basic fallback plan when LLM fails\"\"\" print(f\"Generating fallback plan for: {command}\")"
 },
 {
  "chapter": "Week 13",
  "week": 13,
  "title": "Conversational Robotics and Capstone Integration",
  "heading": "Natural Language Understanding with LLMs",
  "url": "/docs/week13/conversational-robotics",
  "text": "original_command, 'confidence': 0.7 } def generate_fallback_plan(self, command: str) -> Dict: \"\"\"Generate a basic fallback plan when LLM fails\"\"\" print(f\"Generating fallback plan for: {command}\") # Simple keyword-based planning if 'clean' in command.lower() or 'tidy' in command.lower(): action_sequence = [ { 'action': 'detect_objects', 'parameters': {'object_types': ['trash', 'litter']}, 'description': 'Detect objects that need to be cleaned', 'dependencies': [], 'confidence': 0.8 }, { 'action': 'move_to', 'parameters': {'location': 'nearest_trash_location'}, 'description': 'Move to location of detected object', 'dependencies': ['objects_detected'], 'confidence': 0.7 }, { 'action': 'pick_object', 'parameters': {'object_name': 'detected_object'}, 'description': 'Pick up the object', 'dependencies': ['at_object_location'], 'confidence': 0.6 }, { 'action': 'move_to', 'parameters': {'location': 'trash_bin'}, 'description': 'Move to trash bin', 'dependencies': ['object_picked'], 'confidence': 0.7 }, { 'action': 'place_object', 'parameters': {'object_name': 'picked_object', 'location': 'trash_bin'}, 'description': 'Place object in trash bin', 'dependencies': ['at_trash_bin'], 'confidence': 0.8 } ] elif 'go to' in command.lower() or 'navigate to' in command.lower(): # Extract destination from command location_match = re.search(r'(?:to|at|in)\\s+([a-zA-Z\\s]+)', command.lower()) location = location_match.group(1).strip() if location_match else 'unknown location'"
 },
 {
  "chapter": "Week 13",
  "week": 13,
  "title": "Conversational Robotics and Capstone Integration",
  "heading": "Natural Language Understanding with LLMs",
  "url": "/docs/week13/conversational-robotics",
  "text": "# Extract destination from command location_match = re.search(r'(?:to|at|in)\\s+([a-zA-Z\\s]+)', command.lower()) location = location_match.group(1).strip() if location_match else 'unknown location' action_sequence = [ { 'action': 'localize_robot', 'parameters': {}, 'description': 'Determine current robot position', 'dependencies': [], 'confidence': 0.9 }, { 'action': 'move_to', 'parameters': {'location': location}, 'description': f'Move to {location}', 'dependencies': ['robot_localized'], 'confidence': 0.8 } ] elif '?' in command:  # Question action_sequence = [ { 'action': 'answer_question', 'parameters': {'question': command}, 'description': f'Answer the question: {command}', 'dependencies': [], 'confidence': 0.7 } ] else: # Default: just detect and report action_sequence = [ { 'action': 'detect_objects', 'parameters': {'object_types': ['all']}, 'description': 'Detect objects in environment', 'dependencies': [], 'confidence': 0.8 } ] return { 'success': True, 'action_sequence': action_sequence, 'original_command': command, 'confidence': 0.6 }"
 },
 {
  "chapter": "Week 13",
  "week": 13,
  "title": "Conversational Robotics and Capstone Integration",
  "heading": "Dialog Management System",
  "url": "/docs/week13/conversational-robotics",
  "text": "from dataclasses import dataclass from typing import Dict, List, Any, Optional @dataclass class ConversationTurn: \"\"\"Represents a single turn in a conversation\"\"\" id: str user_input: str robot_response: str timestamp: float context: Dict action_sequence: List[Dict] class DialogManager: \"\"\"Manage conversation flow and context\"\"\" def __init__(self): self.conversations = {}  # Store multiple conversations self.current_conversation_id = None self.max_conversation_history = 10  # Keep last 10 turns def start_conversation(self) -> str: \"\"\"Start a new conversation\"\"\" conversation_id = str(uuid.uuid4()) self.conversations[conversation_id] = [] self.current_conversation_id = conversation_id return conversation_id def add_turn(self, user_input: str, robot_response: str, context: Dict, action_sequence: List[Dict]): \"\"\"Add a turn to the current conversation\"\"\" if self.current_conversation_id: turn = ConversationTurn( id=str(uuid.uuid4()), user_input=user_input, robot_response=robot_response, timestamp=time.time(), context=context, action_sequence=action_sequence ) conversation = self.conversations[self.current_conversation_id] conversation.append(turn)"
 },
 {
  "chapter": "Week 13",
  "week": 13,
  "title": "Conversational Robotics and Capstone Integration",
  "heading": "Dialog Management System",
  "url": "/docs/week13/conversational-robotics",
  "text": "robot_response=robot_response, timestamp=time.time(), context=context, action_sequence=action_sequence ) conversation = self.conversations[self.current_conversation_id] conversation.append(turn) # Trim conversation if too long if len(conversation) > self.max_conversation_history: conversation.pop(0) def get_context(self) -> Dict: \"\"\"Get current conversation context\"\"\" if not self.current_conversation_id: return {} conversation = self.conversations.get(self.current_conversation_id, []) if not conversation: return {} # Return the context from the last turn return conversation[-1].context def infer_missing_information(self, command: str) -> Dict: \"\"\"Infer missing information from conversation context\"\"\" context = self.get_context() # Example: If user says \"pick it up\" but doesn't specify object, # infer from previous context if 'it' in command.lower() and context.get('last_detected_object'): return {'inferred_object': context['last_detected_object']} # Example: If user says \"go there\" but doesn't specify location, # infer from previous context if 'there' in command.lower() and context.get('last_mentioned_location'): return {'inferred_location': context['last_mentioned_location']}"
 },
 {
  "chapter": "Week 13",
  "week": 13,
  "title": "Conversational Robotics and Capstone Integration",
  "heading": "Dialog Management System",
  "url": "/docs/week13/conversational-robotics",
  "text": "but doesn't specify location, # infer from previous context if 'there' in command.lower() and context.get('last_mentioned_location'): return {'inferred_location': context['last_mentioned_location']} return {} def generate_response(self, intent: str, entities: Dict, execution_result: Dict) -> str: \"\"\"Generate appropriate robot response\"\"\" response_templates = { 'navigation': { 'success': f\"I'm on my way to the {entities.get('location', 'destination')}.\", 'failure': f\"I couldn't reach the {entities.get('location', 'destination')}. Is there another way?\" }, 'manipulation': { 'success': f\"I've picked up the {entities.get('object', 'object')}.\", 'failure': f\"I couldn't pick up the {entities.get('object', 'object')}. It might be too heavy or in a difficult position.\" }, 'question': { 'answered': f\"{execution_result.get('answer', 'I have provided the information you requested.')}\", 'unanswered': \"I don't have enough information to answer that question. Could you provide more details?\" }, 'greeting': { 'greeting': \"Hello! How can I assist you today?\", 'response': \"Nice to meet you! I'm ready to help.\" } } success = execution_result.get('success', False)"
 },
 {
  "chapter": "Week 13",
  "week": 13,
  "title": "Conversational Robotics and Capstone Integration",
  "heading": "Dialog Management System",
  "url": "/docs/week13/conversational-robotics",
  "text": "you provide more details?\" }, 'greeting': { 'greeting': \"Hello! How can I assist you today?\", 'response': \"Nice to meet you! I'm ready to help.\" } } success = execution_result.get('success', False) if intent in response_templates: if success: return response_templates[intent].get('success', response_templates[intent].get('greeting', 'Okay')) else: return response_templates[intent].get('failure', response_templates[intent].get('unanswered', 'I encountered an issue')) else: return \"I understand. How else can I help you?\" class SpeechSynthesizer: \"\"\"Text-to-speech system for robot responses\"\"\" def __init__(self): try: self.synthesizer = pyttsx3.init() # Configure speech properties self.synthesizer.setProperty('rate', 150)  # Words per minute self.synthesizer.setProperty('volume', 0.8)  # Volume level # Get available voices voices = self.synthesizer.getProperty('voices') if voices: self.synthesizer.setProperty('voice', voices[0].id)  # Use first voice except ImportError: print(\"pyttsx3 not available, using print statements only\") self.synthesizer = None"
 },
 {
  "chapter": "Week 13",
  "week": 13,
  "title": "Conversational Robotics and Capstone Integration",
  "heading": "Dialog Management System",
  "url": "/docs/week13/conversational-robotics",
  "text": "if voices: self.synthesizer.setProperty('voice', voices[0].id)  # Use first voice except ImportError: print(\"pyttsx3 not available, using print statements only\") self.synthesizer = None def speak(self, text: str, blocking: bool = True): \"\"\"Speak the text\"\"\" if self.synthesizer: self.synthesizer.say(text) if blocking: self.synthesizer.runAndWait() else: print(f\"Robot says: {text}\") def set_speech_properties(self, rate: int = None, volume: float = None, voice: str = None): \"\"\"Adjust speech properties\"\"\" if self.synthesizer: if rate is not None: self.synthesizer.setProperty('rate', rate) if volume is not None: self.synthesizer.setProperty('volume', volume) if voice is not None: self.synthesizer.setProperty('voice', voice)"
 },
 {
  "chapter": "Week 13",
  "week": 13,
  "title": "Conversational Robotics and Capstone Integration",
  "heading": "Complete Conversational Robot System",
  "url": "/docs/week13/conversational-robotics",
  "text": "from rclpy.node import Node from sensor_msgs.msg import Image, Imu from geometry_msgs.msg import Twist, PoseStamped from std_msgs.msg import String from builtin_interfaces.msg import Time class ConversationalRobotNode(Node): \"\"\"Complete conversational robot node integrating all components\"\"\" def __init__(self, openai_api_key: str = None): super().__init__('conversational_robot') # Initialize components self.speech_recognizer = AdvancedSpeechRecognizer(openai_api_key) self.nlu_system = NaturalLanguageUnderstanding(openai_api_key) self.dialog_manager = DialogManager() self.speech_synthesizer = SpeechSynthesizer() # Robot state and capabilities self.robot_capabilities = [ 'navigation', 'manipulation', 'perception', 'greeting', 'object_detection', 'mapping', 'grasping', 'placement' ] # Publishers and subscribers self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10) self.speech_pub = self.create_publisher(String, '/robot_speech', 10) self.action_status_pub = self.create_publisher(String, '/action_status', 10)"
 },
 {
  "chapter": "Week 13",
  "week": 13,
  "title": "Conversational Robotics and Capstone Integration",
  "heading": "Complete Conversational Robot System",
  "url": "/docs/week13/conversational-robotics",
  "text": "= self.create_publisher(Twist, '/cmd_vel', 10) self.speech_pub = self.create_publisher(String, '/robot_speech', 10) self.action_status_pub = self.create_publisher(String, '/action_status', 10) # Subscribers for sensor data self.image_sub = self.create_subscription( Image, '/camera/image_rect_color', self.image_callback, 10 ) self.imu_sub = self.create_subscription( Imu, '/imu/data', self.imu_callback, 10 ) # Timer for conversation loop self.conversation_timer = self.create_timer(1.0, self.conversation_loop) # Current robot state self.current_image = None self.current_imu = None self.robot_pose = None # Conversation state self.is_active = False self.last_command_time = time.time() self.command_timeout = 30.0  # seconds def image_callback(self, msg): \"\"\"Process camera image for visual context\"\"\" self.current_image = msg def imu_callback(self, msg): \"\"\"Process IMU data for orientation and balance\"\"\" self.current_imu = msg"
 },
 {
  "chapter": "Week 13",
  "week": 13,
  "title": "Conversational Robotics and Capstone Integration",
  "heading": "Complete Conversational Robot System",
  "url": "/docs/week13/conversational-robotics",
  "text": "msg): \"\"\"Process camera image for visual context\"\"\" self.current_image = msg def imu_callback(self, msg): \"\"\"Process IMU data for orientation and balance\"\"\" self.current_imu = msg def conversation_loop(self): \"\"\"Main conversation processing loop\"\"\" if not self.is_active: # Check for wake word to activate if self.speech_recognizer.listen_for_wake_word(timeout=1.0): self.activate_conversation() else: # Check if conversation should timeout if time.time() - self.last_command_time > self.command_timeout: self.deactivate_conversation() self.speech_synthesizer.speak(\"Conversation timeout. Please say wake word to continue.\") return # Listen for command result = self.speech_recognizer.listen_for_command(timeout=5.0) if result: self.process_command(result.text) self.last_command_time = time.time() def activate_conversation(self): \"\"\"Activate conversation mode\"\"\" self.is_active = True self.last_command_time = time.time() self.dialog_manager.start_conversation() self.speech_synthesizer.speak(\"Hello! I'm ready to help. What would you like me to do?\") self.get_logger().info(\"Conversation activated\")"
 },
 {
  "chapter": "Week 13",
  "week": 13,
  "title": "Conversational Robotics and Capstone Integration",
  "heading": "Complete Conversational Robot System",
  "url": "/docs/week13/conversational-robotics",
  "text": "= time.time() self.dialog_manager.start_conversation() self.speech_synthesizer.speak(\"Hello! I'm ready to help. What would you like me to do?\") self.get_logger().info(\"Conversation activated\") def deactivate_conversation(self): \"\"\"Deactivate conversation mode\"\"\" self.is_active = False self.get_logger().info(\"Conversation deactivated\") def process_command(self, command: str): \"\"\"Process natural language command\"\"\" self.get_logger().info(f\"Processing command: {command}\") # Get contextual information context = self.get_environment_context() # Parse command parsed_command = self.speech_recognizer.get_contextual_command(command) # Understand command with NLU understanding_result = self.nlu_system.understand_command( parsed_command['parsed_command']['original_command'], self.robot_capabilities ) if understanding_result['success']: # Execute action sequence execution_result = self.execute_action_sequence( understanding_result['action_sequence'] ) # Generate response response = self.dialog_manager.generate_response( parsed_command['action'], {'objects': parsed_command['objects'], 'locations': parsed_command['locations']}, execution_result )"
 },
 {
  "chapter": "Week 13",
  "week": 13,
  "title": "Conversational Robotics and Capstone Integration",
  "heading": "Complete Conversational Robot System",
  "url": "/docs/week13/conversational-robotics",
  "text": ") # Generate response response = self.dialog_manager.generate_response( parsed_command['action'], {'objects': parsed_command['objects'], 'locations': parsed_command['locations']}, execution_result ) # Speak response self.speech_synthesizer.speak(response) # Add to conversation history self.dialog_manager.add_turn( command, response, context, understanding_result['action_sequence'] ) # Publish robot speech speech_msg = String() speech_msg.data = response self.speech_pub.publish(speech_msg) else: # Failed to understand command self.speech_synthesizer.speak(\"I'm sorry, I didn't understand that command. Could you please rephrase it?\") self.get_logger().warn(f\"Failed to understand command: {command}\") def get_environment_context(self) -> Dict: \"\"\"Get current environment context\"\"\" context = {} # Add visual context if available if self.current_image: # In practice, this would process the image to extract context context['has_visual_data'] = True context['image_timestamp'] = self.current_image.header.stamp.sec + self.current_image.header.stamp.nanosec * 1e-9"
 },
 {
  "chapter": "Week 13",
  "week": 13,
  "title": "Conversational Robotics and Capstone Integration",
  "heading": "Complete Conversational Robot System",
  "url": "/docs/week13/conversational-robotics",
  "text": "this would process the image to extract context context['has_visual_data'] = True context['image_timestamp'] = self.current_image.header.stamp.sec + self.current_image.header.stamp.nanosec * 1e-9 # Add IMU context if self.current_imu: context['orientation'] = [ self.current_imu.orientation.x, self.current_imu.orientation.y, self.current_imu.orientation.z, self.current_imu.orientation.w ] context['angular_velocity'] = [ self.current_imu.angular_velocity.x, self.current_imu.angular_velocity.y, self.current_imu.angular_velocity.z ] # Add robot state context['robot_pose'] = self.robot_pose context['robot_capabilities'] = self.robot_capabilities return context def execute_action_sequence(self, action_sequence: List[Dict]) -> Dict: \"\"\"Execute a sequence of actions\"\"\" results = [] success = True for i, action in enumerate(action_sequence): self.get_logger().info(f\"Executing action {i+1}/{len(action_sequence)}: {action['action']}\") # Execute action based on type result = self.execute_single_action(action) results.append(result) if not result.get('success', False): success = False self.get_logger().error(f\"Action failed: {action['action']}\") break"
 },
 {
  "chapter": "Week 13",
  "week": 13,
  "title": "Conversational Robotics and Capstone Integration",
  "heading": "Complete Conversational Robot System",
  "url": "/docs/week13/conversational-robotics",
  "text": "on type result = self.execute_single_action(action) results.append(result) if not result.get('success', False): success = False self.get_logger().error(f\"Action failed: {action['action']}\") break # Wait between actions to allow completion time.sleep(0.5) return { 'success': success, 'action_results': results, 'completed_actions': len([r for r in results if r.get('success', False)]) } def execute_single_action(self, action: Dict) -> Dict: \"\"\"Execute a single action\"\"\" action_type = action['action'] parameters = action.get('parameters', {}) if action_type == 'move_to': return self.execute_navigation_action(parameters) elif action_type == 'pick_object': return self.execute_manipulation_action(parameters) elif action_type == 'detect_objects': return self.execute_perception_action(parameters) elif action_type == 'greet_person': return self.execute_social_action(parameters) elif action_type == 'answer_question': return self.execute_question_answer_action(parameters) else: return { 'success': False, 'error': f'Unknown action type: {action_type}', 'action_executed': action_type }"
 },
 {
  "chapter": "Week 13",
  "week": 13,
  "title": "Conversational Robotics and Capstone Integration",
  "heading": "Complete Conversational Robot System",
  "url": "/docs/week13/conversational-robotics",
  "text": "== 'answer_question': return self.execute_question_answer_action(parameters) else: return { 'success': False, 'error': f'Unknown action type: {action_type}', 'action_executed': action_type } def execute_navigation_action(self, parameters: Dict) -> Dict: \"\"\"Execute navigation action\"\"\" try: target_location = parameters.get('location', 'unknown') # In a real system, this would use Nav2 to navigate # For simulation, we'll just publish a command cmd_msg = Twist() cmd_msg.linear.x = 0.5  # Move forward at 0.5 m/s cmd_msg.angular.z = 0.1  # Slight turn self.cmd_vel_pub.publish(cmd_msg) self.get_logger().info(f\"Moving to {target_location}\") # Simulate navigation completion after delay time.sleep(2.0) # Stop movement stop_msg = Twist() self.cmd_vel_pub.publish(stop_msg) return { 'success': True, 'action_executed': 'move_to', 'target_location': target_location } except Exception as e: return { 'success': False, 'error': str(e), 'action_executed': 'move_to' } def execute_manipulation_action(self, parameters: Dict) -> Dict: \"\"\"Execute manipulation action\"\"\" try: object_name = parameters.get('object_name', 'unknown') self.get_logger().info(f\"Attempting to pick up {object_name}\")"
 },
 {
  "chapter": "Week 13",
  "week": 13,
  "title": "Conversational Robotics and Capstone Integration",
  "heading": "Complete Conversational Robot System",
  "url": "/docs/week13/conversational-robotics",
  "text": "parameters: Dict) -> Dict: \"\"\"Execute manipulation action\"\"\" try: object_name = parameters.get('object_name', 'unknown') self.get_logger().info(f\"Attempting to pick up {object_name}\") # In a real system, this would control robot arms/grippers # For simulation, we'll just log the action time.sleep(3.0)  # Simulate manipulation time return { 'success': True, 'action_executed': 'pick_object', 'object_name': object_name } except Exception as e: return { 'success': False, 'error': str(e), 'action_executed': 'pick_object' } def execute_perception_action(self, parameters: Dict) -> Dict: \"\"\"Execute perception action\"\"\" try: object_types = parameters.get('object_types', ['all']) self.get_logger().info(f\"Detecting objects: {object_types}\") # In a real system, this would process camera/sensor data # For simulation, return dummy detection detected_objects = [ {'name': 'cup', 'confidence': 0.85, 'position': [1.0, 0.5, 0.0]}, {'name': 'chair', 'confidence': 0.92, 'position': [2.0, -0.2, 0.0]} ] # Update context with detected objects context = self.dialog_manager.get_context() context['last_detected_objects'] = detected_objects"
 },
 {
  "chapter": "Week 13",
  "week": 13,
  "title": "Conversational Robotics and Capstone Integration",
  "heading": "Complete Conversational Robot System",
  "url": "/docs/week13/conversational-robotics",
  "text": "'chair', 'confidence': 0.92, 'position': [2.0, -0.2, 0.0]} ] # Update context with detected objects context = self.dialog_manager.get_context() context['last_detected_objects'] = detected_objects return { 'success': True, 'action_executed': 'detect_objects', 'detected_objects': detected_objects } except Exception as e: return { 'success': False, 'error': str(e), 'action_executed': 'detect_objects' } def execute_social_action(self, parameters: Dict) -> Dict: \"\"\"Execute social interaction action\"\"\" try: greeting_type = parameters.get('greeting_type', 'casual') if greeting_type == 'casual': greeting = \"Hello! Nice to meet you.\" elif greeting_type == 'formal': greeting = \"Good day. How may I assist you?\" else: greeting = \"Hi there!\" self.speech_synthesizer.speak(greeting) return { 'success': True, 'action_executed': 'greet_person', 'greeting': greeting } except Exception as e: return { 'success': False, 'error': str(e), 'action_executed': 'greet_person' } def execute_question_answer_action(self, parameters: Dict) -> Dict: \"\"\"Execute question answering action\"\"\" try: question = parameters.get('question', '') self.get_logger().info(f\"Answering question: {question}\")"
 },
 {
  "chapter": "Week 13",
  "week": 13,
  "title": "Conversational Robotics and Capstone Integration",
  "heading": "Complete Conversational Robot System",
  "url": "/docs/week13/conversational-robotics",
  "text": "parameters: Dict) -> Dict: \"\"\"Execute question answering action\"\"\" try: question = parameters.get('question', '') self.get_logger().info(f\"Answering question: {question}\") # In a real system, this would use an LLM to generate answers # For simulation, return a simple answer answer = f\"I understand your question about '{question[:20]}...'. \" \\ \"I can help with various tasks including navigation, \" \\ \"object manipulation, and information retrieval.\" self.speech_synthesizer.speak(answer) return { 'success': True, 'action_executed': 'answer_question', 'question': question, 'answer': answer } except Exception as e: return { 'success': False, 'error': str(e), 'action_executed': 'answer_question' } def main(): \"\"\"Main function to run the conversational robot\"\"\" rclpy.init() # Get OpenAI API key from parameter or environment api_key = os.getenv('OPENAI_API_KEY') if not api_key: print(\"Warning: OPENAI_API_KEY not found in environment. Some features may be limited.\") robot_node = ConversationalRobotNode(api_key) try: rclpy.spin(robot_node) except KeyboardInterrupt: robot_node.get_logger().info('Shutting down conversational robot') finally: robot_node.destroy_node() rclpy.shutdown()"
 },
 {
  "chapter": "Week 13",
  "week": 13,
  "title": "Conversational Robotics and Capstone Integration",
  "heading": "Complete Conversational Robot System",
  "url": "/docs/week13/conversational-robotics",
  "text": "try: rclpy.spin(robot_node) except KeyboardInterrupt: robot_node.get_logger().info('Shutting down conversational robot') finally: robot_node.destroy_node() rclpy.shutdown() if __name__ == '__main__': main()"
 },
 {
  "chapter": "Week 13",
  "week": 13,
  "title": "Conversational Robotics and Capstone Integration",
  "heading": "Complete Integration Example",
  "url": "/docs/week13/conversational-robotics",
  "text": "class AutonomousHumanoidCapstone: \"\"\"Complete capstone implementation: Autonomous Humanoid with Conversational AI\"\"\" def __init__(self, openai_api_key: str = None): # Initialize all subsystems self.speech_system = AdvancedSpeechRecognizer(openai_api_key) self.nlu_system = NaturalLanguageUnderstanding(openai_api_key) self.dialog_system = DialogManager() self.speech_synthesizer = SpeechSynthesizer() self.vision_system = IsaacPerceptionSystem() self.control_system = HumanoidController() self.navigation_system = HumanoidNavigationSystem() self.manipulation_system = HumanoidManipulationSystem() self.safety_system = SafetyMonitor() # Initialize conversation state self.conversation_active = False self.current_task = None self.task_progress = 0.0 def start_capstone_demo(self): \"\"\"Start the complete capstone demonstration\"\"\" print(\"Starting Autonomous Humanoid Capstone Demo...\") print(\"Say 'Hey Robot' to activate conversation mode\") while True: try: # Listen for wake word if self.speech_system.listen_for_wake_word(timeout=10.0): print(\"Robot activated! Listening for command...\") # Activate conversation self.activate_conversation()"
 },
 {
  "chapter": "Week 13",
  "week": 13,
  "title": "Conversational Robotics and Capstone Integration",
  "heading": "Complete Integration Example",
  "url": "/docs/week13/conversational-robotics",
  "text": "True: try: # Listen for wake word if self.speech_system.listen_for_wake_word(timeout=10.0): print(\"Robot activated! Listening for command...\") # Activate conversation self.activate_conversation() # Process commands until conversation ends while self.conversation_active: command_result = self.speech_system.listen_for_command(timeout=10.0) if command_result: self.process_command(command_result.text) else: # No command received, check if conversation should end time.sleep(1.0) # End conversation after period of inactivity # (would be implemented with a timer in a real system) time.sleep(0.1)  # Small delay to prevent busy waiting except KeyboardInterrupt: print(\"\\nShutting down capstone demo...\") break def activate_conversation(self): \"\"\"Activate conversation mode\"\"\" self.conversation_active = True self.dialog_system.start_conversation() # Robot performs activation gesture self.control_system.execute_gesture('attention_pose') # Speak activation message self.speech_synthesizer.speak(\"Hello! I'm your humanoid assistant. How can I help you today?\")"
 },
 {
  "chapter": "Week 13",
  "week": 13,
  "title": "Conversational Robotics and Capstone Integration",
  "heading": "Complete Integration Example",
  "url": "/docs/week13/conversational-robotics",
  "text": "activation gesture self.control_system.execute_gesture('attention_pose') # Speak activation message self.speech_synthesizer.speak(\"Hello! I'm your humanoid assistant. How can I help you today?\") def process_command(self, command: str): \"\"\"Process natural language command in the capstone system\"\"\" print(f\"Processing command: {command}\") # Get environment context context = self.get_environment_context() # Parse command contextually parsed_command = self.speech_system.get_contextual_command(command) # Understand command with NLU understanding_result = self.nlu_system.understand_command( command, self.control_system.get_capabilities() ) if understanding_result['success']: # Execute the action sequence execution_result = self.execute_capstone_task( understanding_result['action_sequence'] ) # Generate response based on execution response = self.dialog_system.generate_response( parsed_command['action'], parsed_command, execution_result ) # Speak response self.speech_synthesizer.speak(response) # Log conversation turn self.dialog_system.add_turn( command, response, context, understanding_result['action_sequence'] )"
 },
 {
  "chapter": "Week 13",
  "week": 13,
  "title": "Conversational Robotics and Capstone Integration",
  "heading": "Complete Integration Example",
  "url": "/docs/week13/conversational-robotics",
  "text": "execution_result ) # Speak response self.speech_synthesizer.speak(response) # Log conversation turn self.dialog_system.add_turn( command, response, context, understanding_result['action_sequence'] ) # Check if this was the final action in a task if self.is_task_complete(understanding_result['action_sequence']): self.complete_task() else: # Handle command understanding failure self.speech_synthesizer.speak( \"I'm sorry, I couldn't understand that command. Could you please rephrase it?\" ) def get_environment_context(self) -> Dict: \"\"\"Get comprehensive environment context\"\"\" # Get visual information visual_context = self.vision_system.get_current_scene_analysis() # Get robot state robot_state = self.control_system.get_current_state() # Get navigation context navigation_context = self.navigation_system.get_localization_info() # Combine all contexts full_context = { 'visual': visual_context, 'robot_state': robot_state, 'navigation': navigation_context, 'timestamp': time.time() } return full_context def execute_capstone_task(self, action_sequence: List[Dict]) -> Dict: \"\"\"Execute a complete capstone task with multiple action types\"\"\" task_results = [] overall_success = True"
 },
 {
  "chapter": "Week 13",
  "week": 13,
  "title": "Conversational Robotics and Capstone Integration",
  "heading": "Complete Integration Example",
  "url": "/docs/week13/conversational-robotics",
  "text": "} return full_context def execute_capstone_task(self, action_sequence: List[Dict]) -> Dict: \"\"\"Execute a complete capstone task with multiple action types\"\"\" task_results = [] overall_success = True for i, action in enumerate(action_sequence): print(f\"Executing action {i+1}/{len(action_sequence)}: {action['action']}\") # Check safety before each action if not self.safety_system.check_safety(): print(\"Safety check failed, stopping execution\") return { 'success': False, 'error': 'Safety constraint violated', 'completed_actions': len(task_results) }"
 },
 {
  "chapter": "Week 13",
  "week": 13,
  "title": "Conversational Robotics and Capstone Integration",
  "heading": "Complete Integration Example",
  "url": "/docs/week13/conversational-robotics",
  "text": "if not self.safety_system.check_safety(): print(\"Safety check failed, stopping execution\") return { 'success': False, 'error': 'Safety constraint violated', 'completed_actions': len(task_results) } # Execute action based on type if action['action'] == 'detect_objects': result = self.vision_system.detect_objects( object_types=action['parameters'].get('object_types', ['all']) ) elif action['action'] == 'move_to': result = self.navigation_system.navigate_to( location=action['parameters'].get('location', 'unknown') ) elif action['action'] == 'localize_robot': result = self.navigation_system.localize() elif action['action'] == 'pick_object': result = self.manipulation_system.pick_object( object_name=action['parameters'].get('object_name', 'unknown') ) elif action['action'] == 'place_object': result = self.manipulation_system.place_object( object_name=action['parameters'].get('object_name', 'unknown'), location=action['parameters'].get('location', 'default') ) elif action['action'] == 'greet_person': result = self.control_system.execute_social_behavior( behavior_type='greeting', parameters=action['parameters'] ) elif action['action'] == 'answer_question': result = self.answer_question( question=action['parameters'].get('question', ''), context=action['parameters'].get('context', {}) ) else: result = { 'success': False, 'error': f'Unknown action: {action[\"action\"]}', 'action_executed': action['action'] }"
 },
 {
  "chapter": "Week 13",
  "week": 13,
  "title": "Conversational Robotics and Capstone Integration",
  "heading": "Complete Integration Example",
  "url": "/docs/week13/conversational-robotics",
  "text": "''), context=action['parameters'].get('context', {}) ) else: result = { 'success': False, 'error': f'Unknown action: {action[\"action\"]}', 'action_executed': action['action'] } task_results.append(result) if not result.get('success', False): overall_success = False print(f\"Action failed: {result.get('error', 'Unknown error')}\") break return { 'success': overall_success, 'task_results': task_results, 'completed_actions': len([r for r in task_results if r.get('success', False)]), 'total_actions': len(action_sequence) } def is_task_complete(self, action_sequence: List[Dict]) -> bool: \"\"\"Check if the current task is complete\"\"\" # In a real system, this would check task-specific completion criteria # For now, we'll just return True to indicate task completion return True def complete_task(self): \"\"\"Handle task completion\"\"\" if self.current_task: print(f\"Task completed: {self.current_task}\") self.current_task = None self.task_progress = 0.0"
 },
 {
  "chapter": "Week 13",
  "week": 13,
  "title": "Conversational Robotics and Capstone Integration",
  "heading": "Complete Integration Example",
  "url": "/docs/week13/conversational-robotics",
  "text": "task completion return True def complete_task(self): \"\"\"Handle task completion\"\"\" if self.current_task: print(f\"Task completed: {self.current_task}\") self.current_task = None self.task_progress = 0.0 def answer_question(self, question: str, context: Dict) -> Dict: \"\"\"Answer questions using integrated knowledge\"\"\" try: # Demo response — in a real system this would query the robot's # knowledge base combined with perception data to answer. answer = f\"I can answer questions about my environment and capabilities. \" \\ f\"You asked: '{question}'. Based on my current understanding, \" \\ \"I can provide information about objects I've detected and \" \\ \"tasks I can perform.\" self.speech_synthesizer.speak(answer) return { 'success': True, 'question': question, 'answer': answer, 'confidence': 0.8 } except Exception as e: return { 'success': False, 'error': str(e), 'question': question }"
 },
 {
  "chapter": "Week 13",
  "week": 13,
  "title": "Conversational Robotics and Capstone Integration",
  "heading": "Complete Integration Example",
  "url": "/docs/week13/conversational-robotics",
  "text": "return { 'success': True, 'question': question, 'answer': answer, 'confidence': 0.8 } except Exception as e: return { 'success': False, 'error': str(e), 'question': question } class HumanoidController: \"\"\"Humanoid robot controller for the capstone system\"\"\" def __init__(self): # Initialize humanoid-specific controllers self.balance_controller = HumanoidBalanceController() self.walking_controller = HumanoidWalkingController() self.arm_controller = HumanoidArmController() self.head_controller = HumanoidHeadController() def get_capabilities(self) -> List[str]: \"\"\"Get robot capabilities for NLU system\"\"\" return [ 'navigation', 'manipulation', 'balance', 'greeting', 'object_detection', 'grasping', 'placement', 'social_interaction' ] def execute_gesture(self, gesture_type: str): \"\"\"Execute a specific gesture\"\"\" if gesture_type == 'attention_pose': # Move to attention pose self.head_controller.look_forward() self.arm_controller.move_to_attention_pose() elif gesture_type == 'greeting_wave': # Wave gesture self.arm_controller.wave_greeting()"
 },
 {
  "chapter": "Week 13",
  "week": 13,
  "title": "Conversational Robotics and Capstone Integration",
  "heading": "Complete Integration Example",
  "url": "/docs/week13/conversational-robotics",
  "text": "# Move to attention pose self.head_controller.look_forward() self.arm_controller.move_to_attention_pose() elif gesture_type == 'greeting_wave': # Wave gesture self.arm_controller.wave_greeting() def get_current_state(self) -> Dict: \"\"\"Get current robot state\"\"\" return { 'position': self.walking_controller.get_position(), 'orientation': self.balance_controller.get_orientation(), 'balance_state': self.balance_controller.get_balance_metrics(), 'arm_positions': self.arm_controller.get_joint_positions(), 'head_position': self.head_controller.get_position() } def execute_social_behavior(self, behavior_type: str, parameters: Dict): \"\"\"Execute social interaction behaviors\"\"\" if behavior_type == 'greeting': # Execute greeting behavior self.head_controller.nod() self.arm_controller.wave() return {'success': True, 'behavior_executed': 'greeting'} return {'success': False, 'error': 'Unknown behavior type'} class HumanoidNavigationSystem: \"\"\"Navigation system for humanoid robots\"\"\" def __init__(self): # Initialize navigation components self.localization = HumanoidLocalization() self.path_planner = HumanoidPathPlanner() self.movement_controller = HumanoidMovementController()"
 },
 {
  "chapter": "Week 13",
  "week": 13,
  "title": "Conversational Robotics and Capstone Integration",
  "heading": "Complete Integration Example",
  "url": "/docs/week13/conversational-robotics",
  "text": "def __init__(self): # Initialize navigation components self.localization = HumanoidLocalization() self.path_planner = HumanoidPathPlanner() self.movement_controller = HumanoidMovementController() def navigate_to(self, location: str) -> Dict: \"\"\"Navigate to specified location\"\"\" try: # Plan path to location path = self.path_planner.plan_to_location(location) if not path: return {'success': False, 'error': f'Could not plan path to {location}'} # Execute navigation success = self.movement_controller.follow_path(path) return { 'success': success, 'destination': location, 'path_length': len(path) if path else 0 } except Exception as e: return { 'success': False, 'error': str(e) } def localize(self) -> Dict: \"\"\"Get current robot localization\"\"\" position, orientation = self.localization.get_pose() return { 'success': True, 'position': position, 'orientation': orientation, 'confidence': 0.9 } def get_localization_info(self) -> Dict: \"\"\"Get localization information for context\"\"\" return { 'position': self.localization.get_position(), 'orientation': self.localization.get_orientation(), 'map_frame': 'map', 'odom_frame': 'odom' }"
 },
 {
  "chapter": "Week 13",
  "week": 13,
  "title": "Conversational Robotics and Capstone Integration",
  "heading": "Complete Integration Example",
  "url": "/docs/week13/conversational-robotics",
  "text": "\"\"\"Get localization information for context\"\"\" return { 'position': self.localization.get_position(), 'orientation': self.localization.get_orientation(), 'map_frame': 'map', 'odom_frame': 'odom' } class HumanoidManipulationSystem: \"\"\"Manipulation system for humanoid robots\"\"\" def __init__(self): self.arm_controller = HumanoidArmController() self.gripper_controller = HumanoidGripperController() self.object_detector = IsaacPerceptionSystem() def pick_object(self, object_name: str) -> Dict: \"\"\"Pick up an object\"\"\" try: # Detect object detected_objects = self.object_detector.detect_objects([object_name]) if not detected_objects: return {'success': False, 'error': f'Could not find {object_name}'} # Get object position target_object = detected_objects[0]  # Take first detected instance object_position = target_object['position'] # Approach object approach_success = self.arm_controller.approach_object(object_position) if not approach_success: return {'success': False, 'error': 'Could not approach object'} # Grasp object grasp_success = self.gripper_controller.grasp_object() if not grasp_success: return {'success': False, 'error': 'Could not grasp object'}"
 },
 {
  "chapter": "Week 13",
  "week": 13,
  "title": "Conversational Robotics and Capstone Integration",
  "heading": "Complete Integration Example",
  "url": "/docs/week13/conversational-robotics",
  "text": "False, 'error': 'Could not approach object'} # Grasp object grasp_success = self.gripper_controller.grasp_object() if not grasp_success: return {'success': False, 'error': 'Could not grasp object'} return { 'success': True, 'object_name': object_name, 'object_position': object_position } except Exception as e: return { 'success': False, 'error': str(e) } def place_object(self, object_name: str, location: str) -> Dict: \"\"\"Place object at location\"\"\" try: # Get location coordinates location_coords = self.get_location_coordinates(location) # Move to location move_success = self.arm_controller.move_to_position(location_coords) if not move_success: return {'success': False, 'error': 'Could not move to location'} # Release object release_success = self.gripper_controller.release_object() if not release_success: return {'success': False, 'error': 'Could not release object'} return { 'success': True, 'object_name': object_name, 'location': location, 'placed_position': location_coords } except Exception as e: return { 'success': False, 'error': str(e) }"
 },
 {
  "chapter": "Week 13",
  "week": 13,
  "title": "Conversational Robotics and Capstone Integration",
  "heading": "Complete Integration Example",
  "url": "/docs/week13/conversational-robotics",
  "text": "release object'} return { 'success': True, 'object_name': object_name, 'location': location, 'placed_position': location_coords } except Exception as e: return { 'success': False, 'error': str(e) } def get_location_coordinates(self, location: str) -> List[float]: \"\"\"Get coordinates for named location\"\"\" # Example map of named locations in a demo room — replace with # coordinates from your robot's map. location_map = { 'table': [1.0, 0.0, 0.0], 'counter': [1.5, 0.5, 0.0], 'shelf': [0.5, -1.0, 0.0], 'floor': [0.0, 0.0, -0.5]  # Below surface level } return location_map.get(location, [0.0, 0.0, 0.0])"
 },
 {
  "chapter": "Week 13",
  "week": 13,
  "title": "Conversational Robotics and Capstone Integration",
  "heading": "Performance Evaluation Metrics",
  "url": "/docs/week13/conversational-robotics",
  "text": "from typing import Dict, List class CapstoneEvaluator: \"\"\"Evaluate the performance of the conversational humanoid system\"\"\" def __init__(self): self.metrics = { 'response_accuracy': [], 'execution_success_rate': [], 'interaction_latency': [], 'safety_violations': [], 'user_satisfaction': [] } def evaluate_response_accuracy(self, predicted_action: str, expected_action: str) -> float: \"\"\"Evaluate accuracy of response prediction\"\"\" if predicted_action == expected_action: return 1.0 elif self.actions_are_semantically_similar(predicted_action, expected_action): return 0.8 else: return 0.0 def actions_are_semantically_similar(self, action1: str, action2: str) -> bool: \"\"\"Check if two actions are semantically similar\"\"\" # Define action similarity mappings similar_actions = { 'move_to': ['navigate_to', 'go_to', 'travel_to'], 'pick_object': ['grasp_object', 'take_object', 'lift_object'], 'place_object': ['set_object', 'put_down', 'release_object'], 'detect_objects': ['find_objects', 'locate_objects', 'scan_environment'] }"
 },
 {
  "chapter": "Week 13",
  "week": 13,
  "title": "Conversational Robotics and Capstone Integration",
  "heading": "Performance Evaluation Metrics",
  "url": "/docs/week13/conversational-robotics",
  "text": "'pick_object': ['grasp_object', 'take_object', 'lift_object'], 'place_object': ['set_object', 'put_down', 'release_object'], 'detect_objects': ['find_objects', 'locate_objects', 'scan_environment'] } for base_action, similar_list in similar_actions.items(): if action1 == base_action and action2 in similar_list: return True if action2 == base_action and action1 in similar_list: return True return action1 == action2 def evaluate_execution_success(self, action_sequence: List[Dict]) -> float: \"\"\"Evaluate success rate of action execution\"\"\" successful_actions = sum(1 for action in action_sequence if action.get('success', False)) total_actions = len(action_sequence) if total_actions == 0: return 0.0 return successful_actions / total_actions def measure_interaction_latency(self, start_time: float, end_time: float) -> float: \"\"\"Measure latency of interaction\"\"\" latency = end_time - start_time self.metrics['interaction_latency'].append(latency) return latency def check_safety_compliance(self, safety_monitor: SafetyMonitor) -> Dict: \"\"\"Check safety compliance during interaction\"\"\" safety_status = safety_monitor.get_safety_status()"
 },
 {
  "chapter": "Week 13",
  "week": 13,
  "title": "Conversational Robotics and Capstone Integration",
  "heading": "Performance Evaluation Metrics",
  "url": "/docs/week13/conversational-robotics",
  "text": "return latency def check_safety_compliance(self, safety_monitor: SafetyMonitor) -> Dict: \"\"\"Check safety compliance during interaction\"\"\" safety_status = safety_monitor.get_safety_status() safety_report = { 'is_safe': safety_status['safe'], 'violations_count': safety_status['violations'], 'emergency_stops': safety_status.get('emergency_stops', 0) } self.metrics['safety_violations'].append(safety_report['violations_count']) return safety_report def evaluate_user_satisfaction(self, user_feedback: str) -> float: \"\"\"Evaluate user satisfaction from feedback\"\"\" # Simple sentiment analysis for user feedback positive_keywords = ['good', 'great', 'excellent', 'helpful', 'perfect', 'nice'] negative_keywords = ['bad', 'poor', 'terrible', 'frustrating', 'wrong', 'disappointing'] feedback_lower = user_feedback.lower() positive_count = sum(1 for word in positive_keywords if word in feedback_lower) negative_count = sum(1 for word in negative_keywords if word in feedback_lower) if positive_count + negative_count == 0: return 0.5  # Neutral if no sentiment words found satisfaction_score = positive_count / (positive_count + negative_count) self.metrics['user_satisfaction'].append(satisfaction_score)"
 },
 {
  "chapter": "Week 13",
  "week": 13,
  "title": "Conversational Robotics and Capstone Integration",
  "heading": "Performance Evaluation Metrics",
  "url": "/docs/week13/conversational-robotics",
  "text": "== 0: return 0.5  # Neutral if no sentiment words found satisfaction_score = positive_count / (positive_count + negative_count) self.metrics['user_satisfaction'].append(satisfaction_score) return satisfaction_score def get_performance_report(self) -> Dict: \"\"\"Generate performance evaluation report\"\"\" report = {} if self.metrics['response_accuracy']: report['avg_response_accuracy'] = np.mean(self.metrics['response_accuracy']) if self.metrics['execution_success_rate']: report['avg_execution_success_rate'] = np.mean(self.metrics['execution_success_rate']) if self.metrics['interaction_latency']: report['avg_interaction_latency'] = np.mean(self.metrics['interaction_latency']) report['max_interaction_latency'] = np.max(self.metrics['interaction_latency']) if self.metrics['safety_violations']: report['total_safety_violations'] = sum(self.metrics['safety_violations']) report['avg_safety_violations'] = np.mean(self.metrics['safety_violations']) if self.metrics['user_satisfaction']: report['avg_user_satisfaction'] = np.mean(self.metrics['user_satisfaction']) return report"
 },
 {
  "chapter": "Week 13",
  "week": 13,
  "title": "Conversational Robotics and Capstone Integration",
  "heading": "Performance Evaluation Metrics",
  "url": "/docs/week13/conversational-robotics",
  "text": "= np.mean(self.metrics['safety_violations']) if self.metrics['user_satisfaction']: report['avg_user_satisfaction'] = np.mean(self.metrics['user_satisfaction']) return report def run_capstone_evaluation(): \"\"\"Run complete evaluation of the capstone system\"\"\" evaluator = CapstoneEvaluator() capstone_system = AutonomousHumanoidCapstone() print(\"Starting capstone system evaluation...\") # Define test scenarios test_scenarios = [ { 'command': 'Please go to the kitchen and bring me a cup', 'expected_actions': ['navigate_to', 'detect_objects', 'pick_object', 'navigate_to'], 'location': 'kitchen' }, { 'command': 'Find the red ball and put it on the table', 'expected_actions': ['detect_objects', 'pick_object', 'navigate_to', 'place_object'], 'location': 'living_room' }, { 'command': 'Tell me what objects you see in the room', 'expected_actions': ['detect_objects', 'answer_question'], 'location': 'office' } ] results = [] for scenario in test_scenarios: print(f\"\\nRunning scenario: {scenario['command']}\") start_time = time.time() # Execute scenario understanding_result = capstone_system.nlu_system.understand_command( scenario['command'], capstone_system.control_system.get_capabilities() )"
 },
 {
  "chapter": "Week 13",
  "week": 13,
  "title": "Conversational Robotics and Capstone Integration",
  "heading": "Performance Evaluation Metrics",
  "url": "/docs/week13/conversational-robotics",
  "text": "start_time = time.time() # Execute scenario understanding_result = capstone_system.nlu_system.understand_command( scenario['command'], capstone_system.control_system.get_capabilities() ) if understanding_result['success']: execution_result = capstone_system.execute_capstone_task( understanding_result['action_sequence'] ) end_time = time.time() latency = evaluator.measure_interaction_latency(start_time, end_time) # Evaluate accuracy predicted_actions = [action['action'] for action in understanding_result['action_sequence']] accuracy = evaluator.evaluate_response_accuracy( str(predicted_actions), str(scenario['expected_actions']) ) # Evaluate execution success success_rate = evaluator.evaluate_execution_success(execution_result['task_results']) # Check safety safety_report = evaluator.check_safety_compliance(capstone_system.safety_system) scenario_result = { 'command': scenario['command'], 'predicted_actions': predicted_actions, 'expected_actions': scenario['expected_actions'], 'accuracy': accuracy, 'success_rate': success_rate, 'latency': latency, 'safety': safety_report, 'passed': accuracy >= 0.7 and success_rate >= 0.8 and safety_report['is_safe'] }"
 },
 {
  "chapter": "Week 13",
  "week": 13,
  "title": "Conversational Robotics and Capstone Integration",
  "heading": "Performance Evaluation Metrics",
  "url": "/docs/week13/conversational-robotics",
  "text": "'accuracy': accuracy, 'success_rate': success_rate, 'latency': latency, 'safety': safety_report, 'passed': accuracy >= 0.7 and success_rate >= 0.8 and safety_report['is_safe'] } results.append(scenario_result) print(f\"Scenario result: {'PASSED' if scenario_result['passed'] else 'FAILED'}\") else: print(\"Failed to understand command\") results.append({ 'command': scenario['command'], 'error': 'Command understanding failed', 'passed': False }) # Generate final report final_report = evaluator.get_performance_report() final_report['test_scenarios'] = len(test_scenarios) final_report['successful_scenarios'] = sum(1 for r in results if r.get('passed', False)) final_report['scenario_success_rate'] = final_report['successful_scenarios'] / len(test_scenarios)"
 },
 {
  "chapter": "Week 13",
  "week": 13,
  "title": "Conversational Robotics and Capstone Integration",
  "heading": "Performance Evaluation Metrics",
  "url": "/docs/week13/conversational-robotics",
  "text": "final_report['successful_scenarios'] = sum(1 for r in results if r.get('passed', False)) final_report['scenario_success_rate'] = final_report['successful_scenarios'] / len(test_scenarios) print(f\"\\nFinal Evaluation Report:\") print(f\"- Scenario Success Rate: {final_report['scenario_success_rate']:.2f}\") print(f\"- Average Response Accuracy: {final_report.get('avg_response_accuracy', 0):.2f}\") print(f\"- Average Execution Success Rate: {final_report.get('avg_execution_success_rate', 0):.2f}\") print(f\"- Average Interaction Latency: {final_report.get('avg_interaction_latency', 0):.2f}s\") print(f\"- Total Safety Violations: {final_report.get('total_safety_violations', 0)}\") return final_report"
 },
 {
  "chapter": "Week 13",
  "week": 13,
  "title": "Conversational Robotics and Capstone Integration",
  "heading": "Hands-on Exercise",
  "url": "/docs/week13/conversational-robotics",
  "text": "Complete the capstone project implementation: 1. Integrate all components: speech recognition, NLU, dialog management, and robot control 2. Implement the complete conversational robot system 3. Test with various natural language commands 4. Evaluate system performance using the provided metrics 5. Optimize for real-time operation 6. Demonstrate the complete autonomous humanoid system"
 },
 {
  "chapter": "Week 13",
  "week": 13,
  "title": "Conversational Robotics and Capstone Integration",
  "heading": "Review Questions",
  "url": "/docs/week13/conversational-robotics",
  "text": "1. How do Vision-Language-Action systems enable more natural human-robot interaction? 2. What are the key challenges in integrating conversational AI with physical robots? 3. How does multimodal perception improve robot understanding of commands? 4. What safety considerations are essential for conversational humanoid robots?"
 },
 {
  "chapter": "Week 13",
  "week": 13,
  "title": "Conversational Robotics and Capstone Integration",
  "heading": "Check Your Understanding",
  "url": "/docs/week13/conversational-robotics",
  "text": "<Quiz quizId=\"vla-intro\" questions={VLA_QUIZZES['vla-intro'].questions} />"
 },
 {
  "chapter": "Week 13",
  "week": 13,
  "title": "Conversational Robotics and Capstone Integration",
  "heading": "Further Reading",
  "url": "/docs/week13/conversational-robotics",
  "text": "- \"Conversational Robotics\" by Bilge Mutlu and Jodi Forlizzi - \"Human-Robot Interaction: An Introduction\" by Kerstin Dautenhahn - \"Spoken Dialogue Systems\" by Julia Hirschberg and Amanda Stent - NVIDIA Isaac ROS Documentation for Conversational AI"
 },
 {
  "chapter": "Week 2",
  "week": 2,
  "title": "Embodied Intelligence",
  "heading": "",
  "url": "/docs/week2/embodied-intelligence",
  "text": "This chapter explores the principles of embodied intelligence and how AI systems can leverage their physical form to enhance cognitive capabilities, focusing on sensorimotor integration and environmental interaction."
 },
 {
  "chapter": "Week 2",
  "week": 2,
  "title": "Embodied Intelligence",
  "heading": "Learning Objectives",
  "url": "/docs/week2/embodied-intelligence",
  "text": "By the end of this week, you will be able to: - Explain the principles of embodied cognition - Understand sensorimotor integration in physical AI systems - Analyze environmental affordances and their role in intelligent behavior - Design systems that leverage morphological computation"
 },
 {
  "chapter": "Week 2",
  "week": 2,
  "title": "Embodied Intelligence",
  "heading": "Foundations of Embodied Cognition",
  "url": "/docs/week2/embodied-intelligence",
  "text": "Embodied cognition is a theoretical framework that challenges traditional views of cognition as computation occurring independently of the body. Instead, it posits that cognitive processes emerge from the dynamic interaction between: - **The agent's body**: Physical form, sensors, and actuators - **The environment**: Physical and social context - **The task**: Specific goals and constraints"
 },
 {
  "chapter": "Week 2",
  "week": 2,
  "title": "Embodied Intelligence",
  "heading": "The Embodied Mind Hypothesis",
  "url": "/docs/week2/embodied-intelligence",
  "text": "Traditional AI approaches treat the mind as a symbol-processing system that operates independently of the body. In contrast, embodied cognition suggests: - Cognition is grounded in sensorimotor experience - The body shapes the kind of cognitive processes that emerge - Environmental interaction is essential for intelligent behavior - Cognitive processes are distributed across brain, body, and environment"
 },
 {
  "chapter": "Week 2",
  "week": 2,
  "title": "Embodied Intelligence",
  "heading": "Sensorimotor Contingencies",
  "url": "/docs/week2/embodied-intelligence",
  "text": "Sensory inputs and motor outputs are not independent but form coupled loops: class SensorMotorCoupling: def __init__(self): self.sensors = ['camera', 'lidar', 'imu', 'force_torque'] self.actuators = ['joints', 'grippers', 'wheels'] self.contingency_matrix = self.build_contingency_matrix() def build_contingency_matrix(self): # Define how actions affect sensory inputs # and how sensory inputs guide actions matrix = { 'camera': ['head_pan_joint', 'head_tilt_joint'], 'lidar': ['base_rotation'], 'imu': ['balance_control'], 'force_torque': ['gripper_control', 'balance'] } return matrix def process(self, sensory_input, motor_command): # Apply sensorimotor contingencies next_sensory_state = self.predict_sensor_response(motor_command) motor_adjustment = self.sensory_guided_action(sensory_input) return motor_adjustment def predict_sensor_response(self, action): # Predict how an action will change sensor readings pass def sensory_guided_action(self, sensor_data): # Use sensor data to guide next action pass"
 },
 {
  "chapter": "Week 2",
  "week": 2,
  "title": "Embodied Intelligence",
  "heading": "LiDAR Systems",
  "url": "/docs/week2/embodied-intelligence",
  "text": "Light Detection and Ranging (LiDAR) systems provide 3D spatial information critical for navigation and mapping: class LIDARSensor: def __init__(self, fov=360, resolution=0.25, max_range=25.0): self.fov = fov  # Field of view in degrees self.resolution = resolution  # Angular resolution in degrees self.max_range = max_range self.scan_points = int(fov / resolution) def process_scan(self, raw_data): \"\"\"Process raw LiDAR scan data\"\"\" # Convert to usable format ranges = np.array(raw_data[:self.scan_points]) angles = np.linspace(0, 2*np.pi, self.scan_points, endpoint=False) # Filter invalid readings valid_mask = (ranges > 0.1) & (ranges < self.max_range) valid_ranges = ranges[valid_mask] valid_angles = angles[valid_mask] # Convert to Cartesian coordinates x = valid_ranges * np.cos(valid_angles) y = valid_ranges * np.sin(valid_angles) return np.column_stack([x, y]) def detect_obstacles(self, scan_data, min_distance=0.5): \"\"\"Detect obstacles in the environment\"\"\" points = self.process_scan(scan_data) obstacles = points[points[:, 0] < min_distance]  # Obstacles within threshold return obstacles"
 },
 {
  "chapter": "Week 2",
  "week": 2,
  "title": "Embodied Intelligence",
  "heading": "Camera Systems",
  "url": "/docs/week2/embodied-intelligence",
  "text": "Visual perception systems provide rich information about the environment: class CameraSystem: def __init__(self, width=640, height=480, fov=60): self.width = width self.height = height self.fov = fov  # Field of view in degrees self.intrinsic_matrix = self.compute_intrinsic_matrix() def compute_intrinsic_matrix(self): \"\"\"Compute camera intrinsic matrix\"\"\" focal_length = self.width / (2 * np.tan(np.radians(self.fov/2))) cx = self.width / 2 cy = self.height / 2 K = np.array([ [focal_length, 0, cx], [0, focal_length, cy], [0, 0, 1] ]) return K def detect_objects(self, image): \"\"\"Detect objects in the camera image\"\"\" # Convert to grayscale gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY) # Apply object detection (simplified example) # In practice, use YOLO, SSD, or other deep learning models objects = [] # Example: detect simple shapes contours, _ = cv2.findContours(gray, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE) for contour in contours: area = cv2.contourArea(contour) if area > 100:  # Minimum area threshold x, y, w, h = cv2.boundingRect(contour) objects.append({ 'bbox': [x, y, w, h], 'center': [x + w/2, y + h/2], 'area': area }) return objects"
 },
 {
  "chapter": "Week 2",
  "week": 2,
  "title": "Embodied Intelligence",
  "heading": "Camera Systems",
  "url": "/docs/week2/embodied-intelligence",
  "text": "if area > 100:  # Minimum area threshold x, y, w, h = cv2.boundingRect(contour) objects.append({ 'bbox': [x, y, w, h], 'center': [x + w/2, y + h/2], 'area': area }) return objects def estimate_depth(self, stereo_left, stereo_right): \"\"\"Estimate depth using stereo vision\"\"\" stereo = cv2.StereoBM_create(numDisparities=16, blockSize=15) disparity = stereo.compute(stereo_left, stereo_right) depth_map = self.disparity_to_depth(disparity) return depth_map def disparity_to_depth(self, disparity): \"\"\"Convert disparity map to depth map\"\"\" # Simplified conversion (requires calibrated stereo setup) baseline = 0.1  # Baseline in meters focal_length = self.intrinsic_matrix[0, 0] depth = (baseline * focal_length) / (disparity + 1e-6)  # Avoid division by zero return depth"
 },
 {
  "chapter": "Week 2",
  "week": 2,
  "title": "Embodied Intelligence",
  "heading": "IMU Systems",
  "url": "/docs/week2/embodied-intelligence",
  "text": "Inertial Measurement Units provide crucial information for balance and navigation: class IMUSensor: def __init__(self): self.acceleration = np.zeros(3)  # x, y, z acceleration self.angular_velocity = np.zeros(3)  # x, y, z angular velocity (gyro) self.orientation = np.array([0, 0, 0, 1])  # quaternion [x, y, z, w] def integrate_gyro(self, dt): \"\"\"Integrate gyroscope data to estimate orientation\"\"\" # Convert angular velocity to quaternion derivative omega = self.angular_velocity omega_quat = np.array([omega[0], omega[1], omega[2], 0]) # Compute quaternion derivative q_dot = 0.5 * self.quaternion_multiply(self.orientation, omega_quat) # Integrate new_orientation = self.orientation + dt * q_dot new_orientation = new_orientation / np.linalg.norm(new_orientation)  # Normalize return new_orientation def quaternion_multiply(self, q1, q2): \"\"\"Multiply two quaternions\"\"\" w1, x1, y1, z1 = q1 w2, x2, y2, z2 = q2 w = w1*w2 - x1*x2 - y1*y2 - z1*z2 x = w1*x2 + x1*w2 + y1*z2 - z1*y2 y = w1*y2 - x1*z2 + y1*w2 + z1*x2 z = w1*z2 + x1*y2 - y1*x2 + z1*w2 return np.array([w, x, y, z])"
 },
 {
  "chapter": "Week 2",
  "week": 2,
  "title": "Embodied Intelligence",
  "heading": "IMU Systems",
  "url": "/docs/week2/embodied-intelligence",
  "text": "y1, z1 = q1 w2, x2, y2, z2 = q2 w = w1*w2 - x1*x2 - y1*y2 - z1*z2 x = w1*x2 + x1*w2 + y1*z2 - z1*y2 y = w1*y2 - x1*z2 + y1*w2 + z1*x2 z = w1*z2 + x1*y2 - y1*x2 + z1*w2 return np.array([w, x, y, z]) def compute_balance_metrics(self): \"\"\"Compute metrics relevant for humanoid balance\"\"\" # Compute tilt angles from accelerometer acc_norm = np.linalg.norm(self.acceleration) if acc_norm > 0: tilt_x = np.arcsin(self.acceleration[1] / acc_norm)  # Roll tilt_y = np.arcsin(-self.acceleration[0] / acc_norm)  # Pitch else: tilt_x = tilt_y = 0 return { 'tilt_x': tilt_x, 'tilt_y': tilt_y, 'angular_velocity': self.angular_velocity, 'orientation': self.orientation }"
 },
 {
  "chapter": "Week 2",
  "week": 2,
  "title": "Embodied Intelligence",
  "heading": "Morphological Computation",
  "url": "/docs/week2/embodied-intelligence",
  "text": "Morphological computation refers to the idea that the physical form of an agent contributes to its intelligent behavior: class MorphologicalComputation: \"\"\"Examples of how physical form contributes to intelligent behavior\"\"\" def compliant_arms(self): \"\"\"Compliant arms naturally adapt to object shapes during grasping\"\"\" # Passive compliance in joints reduces need for precise control return \"Compliant arms can adapt to object shapes without complex control\" def dynamic_walking(self): \"\"\"Dynamic walking exploits natural dynamics of the body\"\"\" # Bipedal walking can exploit pendulum-like dynamics return \"Natural walking dynamics reduce computational requirements\" def sensory_substitution(self): \"\"\"Physical design can substitute for complex sensing\"\"\" # Example: flexible feet provide ground contact information return \"Flexible feet provide tactile feedback through passive deformation\""
 },
 {
  "chapter": "Week 2",
  "week": 2,
  "title": "Embodied Intelligence",
  "heading": "Environmental Affordances",
  "url": "/docs/week2/embodied-intelligence",
  "text": "Affordances are opportunities for action provided by the environment: class AffordanceDetector: def __init__(self): self.affordances = { 'graspable': self.detect_graspable_objects, 'walkable': self.detect_walkable_surfaces, 'sittable': self.detect_sittable_surfaces, 'reachable': self.detect_reachable_objects } def detect_graspable_objects(self, objects): \"\"\"Detect objects that can be grasped\"\"\" graspable = [] for obj in objects: if obj['size'] < 0.3 and obj['weight'] < 5.0:  # Size and weight constraints graspable.append(obj) return graspable def detect_walkable_surfaces(self, environment_map): \"\"\"Detect surfaces suitable for walking\"\"\" # Analyze elevation, slope, and obstacles walkable_regions = [] for region in environment_map: if (region['slope'] < 0.3 and region['elevation_change'] < 0.1 and not region['obstacle']): walkable_regions.append(region) return walkable_regions def detect_affordances(self, perception_data): \"\"\"Detect all affordances in the environment\"\"\" results = {} for affordance_type, detector in self.affordances.items(): results[affordance_type] = detector(perception_data) return results"
 },
 {
  "chapter": "Week 2",
  "week": 2,
  "title": "Embodied Intelligence",
  "heading": "Weekly Hands-On Exercise",
  "url": "/docs/week2/embodied-intelligence",
  "text": "Implement a simple embodied agent that demonstrates sensorimotor coupling: 1. Create a simulation environment with basic obstacles 2. Implement a robot with LiDAR and basic motor control 3. Program simple behaviors that demonstrate: - How sensor data guides motor actions - How motor actions affect future sensor readings - How the environment constrains possible actions"
 },
 {
  "chapter": "Week 2",
  "week": 2,
  "title": "Embodied Intelligence",
  "heading": "Review Questions",
  "url": "/docs/week2/embodied-intelligence",
  "text": "1. How does embodied cognition differ from traditional computational approaches to AI? 2. What are sensorimotor contingencies and why are they important? 3. How does morphological computation reduce the computational burden on the controller? 4. What are environmental affordances and how do they guide behavior?"
 },
 {
  "chapter": "Week 2",
  "week": 2,
  "title": "Embodied Intelligence",
  "heading": "Check Your Understanding",
  "url": "/docs/week2/embodied-intelligence",
  "text": "<Quiz quizId=\"embodied-intro\" questions={PHYSICAL_AI_QUIZZES['embodied-intro'].questions} />"
 },
 {
  "chapter": "Week 2",
  "week": 2,
  "title": "Embodied Intelligence",
  "heading": "Further Reading",
  "url": "/docs/week2/embodied-intelligence",
  "text": "- \"The Embodied Mind\" by Thompson - \"How the Body Shapes the Mind\" by Noë - \"Morphological Computation\" by Pfeifer & Bongard"
 },
 {
  "chapter": "Week 3",
  "week": 3,
  "title": "ROS 2 Architecture and Core Concepts: Nodes and Topics",
  "heading": "",
  "url": "/docs/week3/ros2-nodes-topics",
  "text": "This chapter introduces the Robot Operating System 2 (ROS 2) architecture, focusing on the fundamental concepts of nodes and topics that form the backbone of robotic communication."
 },
 {
  "chapter": "Week 3",
  "week": 3,
  "title": "ROS 2 Architecture and Core Concepts: Nodes and Topics",
  "heading": "Learning Objectives",
  "url": "/docs/week3/ros2-nodes-topics",
  "text": "By the end of this week, you will be able to: - Understand ROS 2 architecture and its core concepts - Create and manage ROS 2 nodes - Implement publishers and subscribers using topics - Build basic ROS 2 packages with Python - Design topic-based communication patterns for robots"
 },
 {
  "chapter": "Week 3",
  "week": 3,
  "title": "ROS 2 Architecture and Core Concepts: Nodes and Topics",
  "heading": "Introduction to ROS 2 Architecture",
  "url": "/docs/week3/ros2-nodes-topics",
  "text": "ROS 2 (Robot Operating System 2) is a flexible framework for writing robot software. Unlike traditional operating systems, ROS 2 is a collection of tools, libraries, and conventions that aim to simplify the task of creating complex and robust robot behavior across a wide variety of robotic platforms."
 },
 {
  "chapter": "Week 3",
  "week": 3,
  "title": "ROS 2 Architecture and Core Concepts: Nodes and Topics",
  "heading": "Key Architectural Components",
  "url": "/docs/week3/ros2-nodes-topics",
  "text": "ROS 2 architecture consists of several key components: 1. **Nodes**: Processes performing computation 2. **Topics**: Named buses over which nodes exchange messages 3. **Messages**: Data structures exchanged between nodes 4. **Services**: Synchronous request/response communication 5. **Actions**: Goal-oriented communication with feedback 6. **Parameters**: Configuration values shared across nodes"
 },
 {
  "chapter": "Week 3",
  "week": 3,
  "title": "ROS 2 Architecture and Core Concepts: Nodes and Topics",
  "heading": "DDS-Based Communication",
  "url": "/docs/week3/ros2-nodes-topics",
  "text": "ROS 2 uses Data Distribution Service (DDS) as its underlying communication middleware, providing: - Real-time performance - Deterministic behavior for multi-robot systems - Distributed system support - Security features out of the box"
 },
 {
  "chapter": "Week 3",
  "week": 3,
  "title": "ROS 2 Architecture and Core Concepts: Nodes and Topics",
  "heading": "Creating ROS 2 Nodes",
  "url": "/docs/week3/ros2-nodes-topics",
  "text": "A node is an executable that uses ROS 2 to communicate with other nodes. Nodes are the fundamental building blocks of a ROS 2 system."
 },
 {
  "chapter": "Week 3",
  "week": 3,
  "title": "ROS 2 Architecture and Core Concepts: Nodes and Topics",
  "heading": "Basic Node Structure",
  "url": "/docs/week3/ros2-nodes-topics",
  "text": "from rclpy.node import Node class MinimalNode(Node): def __init__(self): super().__init__('minimal_node') self.get_logger().info('Hello from ROS 2!') def main(args=None): rclpy.init(args=args) minimal_node = MinimalNode() try: rclpy.spin(minimal_node) except KeyboardInterrupt: pass finally: minimal_node.destroy_node() rclpy.shutdown() if __name__ == '__main__': main()"
 },
 {
  "chapter": "Week 3",
  "week": 3,
  "title": "ROS 2 Architecture and Core Concepts: Nodes and Topics",
  "heading": "Node with Parameters",
  "url": "/docs/week3/ros2-nodes-topics",
  "text": "from rclpy.node import Node class ParameterNode(Node): def __init__(self): super().__init__('parameter_node') # Declare parameters with default values self.declare_parameter('robot_name', 'my_robot') self.declare_parameter('max_velocity', 1.0) self.declare_parameter('debug_mode', False) # Get parameter values self.robot_name = self.get_parameter('robot_name').value self.max_velocity = self.get_parameter('max_velocity').value self.debug_mode = self.get_parameter('debug_mode').value self.get_logger().info(f'Initialized {self.robot_name} with max velocity {self.max_velocity}') def main(args=None): rclpy.init(args=args) node = ParameterNode() try: rclpy.spin(node) except KeyboardInterrupt: pass finally: node.destroy_node() rclpy.shutdown() if __name__ == '__main__': main()"
 },
 {
  "chapter": "Week 3",
  "week": 3,
  "title": "ROS 2 Architecture and Core Concepts: Nodes and Topics",
  "heading": "Topics and Publishers",
  "url": "/docs/week3/ros2-nodes-topics",
  "text": "Topics enable asynchronous, broadcast communication between nodes. A publisher node sends messages to a topic, and subscriber nodes receive those messages. ![ROS 2 nodes and topics: a sensor publisher](/img/diagrams/ros2-nodes-topics.svg)"
 },
 {
  "chapter": "Week 3",
  "week": 3,
  "title": "ROS 2 Architecture and Core Concepts: Nodes and Topics",
  "heading": "Creating a Publisher",
  "url": "/docs/week3/ros2-nodes-topics",
  "text": "from rclpy.node import Node from std_msgs.msg import String class MinimalPublisher(Node): def __init__(self): super().__init__('minimal_publisher') self.publisher_ = self.create_publisher(String, 'topic', 10) timer_period = 0.5  # seconds self.timer = self.create_timer(timer_period, self.timer_callback) self.i = 0 def timer_callback(self): msg = String() msg.data = f'Hello World: {self.i}' self.publisher_.publish(msg) self.get_logger().info(f'Publishing: \"{msg.data}\"') self.i += 1 def main(args=None): rclpy.init(args=args) minimal_publisher = MinimalPublisher() try: rclpy.spin(minimal_publisher) except KeyboardInterrupt: pass finally: minimal_publisher.destroy_node() rclpy.shutdown() if __name__ == '__main__': main()"
 },
 {
  "chapter": "Week 3",
  "week": 3,
  "title": "ROS 2 Architecture and Core Concepts: Nodes and Topics",
  "heading": "Creating a Subscriber",
  "url": "/docs/week3/ros2-nodes-topics",
  "text": "from rclpy.node import Node from std_msgs.msg import String class MinimalSubscriber(Node): def __init__(self): super().__init__('minimal_subscriber') self.subscription = self.create_subscription( String, 'topic', self.listener_callback, 10) self.subscription  # prevent unused variable warning def listener_callback(self, msg): self.get_logger().info(f'I heard: \"{msg.data}\"') def main(args=None): rclpy.init(args=args) minimal_subscriber = MinimalSubscriber() try: rclpy.spin(minimal_subscriber) except KeyboardInterrupt: pass finally: minimal_subscriber.destroy_node() rclpy.shutdown() if __name__ == '__main__': main()"
 },
 {
  "chapter": "Week 3",
  "week": 3,
  "title": "ROS 2 Architecture and Core Concepts: Nodes and Topics",
  "heading": "Quality of Service (QoS) Settings",
  "url": "/docs/week3/ros2-nodes-topics",
  "text": "ROS 2 provides Quality of Service (QoS) settings to configure communication behavior: from rclpy.node import Node from rclpy.qos import QoSProfile, QoSHistoryPolicy, QoSReliabilityPolicy, QoSDurabilityPolicy from std_msgs.msg import String class QoSPublisher(Node): def __init__(self): super().__init__('qos_publisher') # Create a QoS profile with specific settings qos_profile = QoSProfile( history=QoSHistoryPolicy.KEEP_LAST, depth=10, reliability=QoSReliabilityPolicy.RELIABLE, durability=QoSDurabilityPolicy.VOLATILE ) self.publisher_ = self.create_publisher(String, 'qos_topic', qos_profile) timer_period = 0.1 self.timer = self.create_timer(timer_period, self.timer_callback) self.i = 0 def timer_callback(self): msg = String() msg.data = f'QoS message {self.i}' self.publisher_.publish(msg) self.i += 1 def main(args=None): rclpy.init(args=args) qos_publisher = QoSPublisher() try: rclpy.spin(qos_publisher) except KeyboardInterrupt: pass finally: qos_publisher.destroy_node() rclpy.shutdown() if __name__ == '__main__': main()"
 },
 {
  "chapter": "Week 3",
  "week": 3,
  "title": "ROS 2 Architecture and Core Concepts: Nodes and Topics",
  "heading": "Publisher with Custom Message Types",
  "url": "/docs/week3/ros2-nodes-topics",
  "text": "from rclpy.node import Node from sensor_msgs.msg import LaserScan from geometry_msgs.msg import Twist class SensorPublisher(Node): def __init__(self): super().__init__('sensor_publisher') # Publisher for LiDAR data self.lidar_publisher = self.create_publisher(LaserScan, '/scan', 10) # Publisher for velocity commands self.cmd_publisher = self.create_publisher(Twist, '/cmd_vel', 10) # Timer for sensor simulation self.timer = self.create_timer(0.1, self.publish_sensor_data) self.angle = 0.0 def publish_sensor_data(self): # Simulate LiDAR scan scan_msg = LaserScan() scan_msg.header.stamp = self.get_clock().now().to_msg() scan_msg.header.frame_id = 'laser_frame' scan_msg.angle_min = -np.pi / 2 scan_msg.angle_max = np.pi / 2 scan_msg.angle_increment = np.pi / 180  # 1 degree scan_msg.time_increment = 0.0 scan_msg.scan_time = 0.1 scan_msg.range_min = 0.1 scan_msg.range_max = 30.0 # Generate simulated ranges with some obstacles num_ranges = int((scan_msg.angle_max - scan_msg.angle_min) / scan_msg.angle_increment) + 1 ranges = [2.0 + 0.5 * np.sin(self.angle + i * 0.1) for i in range(num_ranges)] scan_msg.ranges = ranges scan_msg.intensities = [100.0] * num_ranges"
 },
 {
  "chapter": "Week 3",
  "week": 3,
  "title": "ROS 2 Architecture and Core Concepts: Nodes and Topics",
  "heading": "Publisher with Custom Message Types",
  "url": "/docs/week3/ros2-nodes-topics",
  "text": "scan_msg.angle_min) / scan_msg.angle_increment) + 1 ranges = [2.0 + 0.5 * np.sin(self.angle + i * 0.1) for i in range(num_ranges)] scan_msg.ranges = ranges scan_msg.intensities = [100.0] * num_ranges self.lidar_publisher.publish(scan_msg) # Publish velocity command (simple navigation) cmd_msg = Twist() cmd_msg.linear.x = 0.5  # Move forward cmd_msg.angular.z = 0.1 * np.sin(self.angle)  # Gentle turn self.cmd_publisher.publish(cmd_msg) self.angle += 0.01 def main(args=None): rclpy.init(args=args) sensor_publisher = SensorPublisher() try: rclpy.spin(sensor_publisher) except KeyboardInterrupt: pass finally: sensor_publisher.destroy_node() rclpy.shutdown() if __name__ == '__main__': main()"
 },
 {
  "chapter": "Week 3",
  "week": 3,
  "title": "ROS 2 Architecture and Core Concepts: Nodes and Topics",
  "heading": "Package Structure",
  "url": "/docs/week3/ros2-nodes-topics",
  "text": "A typical ROS 2 package has the following structure: my_robot_package/ ├── CMakeLists.txt          # Build configuration for C++ ├── package.xml             # Package metadata ├── setup.py                # Python package setup ├── setup.cfg               # Installation configuration ├── my_robot_package/       # Python module │   ├── __init__.py │   └── my_nodes.py └── test/                   # Test files"
 },
 {
  "chapter": "Week 3",
  "week": 3,
  "title": "ROS 2 Architecture and Core Concepts: Nodes and Topics",
  "heading": "package.xml Template",
  "url": "/docs/week3/ros2-nodes-topics",
  "text": "<?xml version=\"1.0\"?> <?xml-model href=\"http://download.ros.org/schema/package_format3.xsd\" schematypens=\"http://www.w3.org/2001/XMLSchema\"?> <package format=\"3\"> <name>my_robot_package</name> <version>0.0.0</version> <description>Example ROS 2 package for robot control</description> <maintainer email=\"user@example.com\">User Name</maintainer> <license>Apache-2.0</license> <depend>rclpy</depend> <depend>std_msgs</depend> <depend>sensor_msgs</depend> <depend>geometry_msgs</depend> <test_depend>ament_copyright</test_depend> <test_depend>ament_flake8</test_depend> <test_depend>ament_pep257</test_depend> <test_depend>python3-pytest</test_depend> <export> <build_type>ament_python</build_type> </export> </package>"
 },
 {
  "chapter": "Week 3",
  "week": 3,
  "title": "ROS 2 Architecture and Core Concepts: Nodes and Topics",
  "heading": "setup.py Template",
  "url": "/docs/week3/ros2-nodes-topics",
  "text": "from setuptools import find_packages, setup package_name = 'my_robot_package' setup( name=package_name, version='0.0.0', packages=find_packages(exclude=['test']), data_files=[ ('share/ament_index/resource_index/packages', ['resource/' + package_name]), ('share/' + package_name, ['package.xml']), ], install_requires=['setuptools'], zip_safe=True, maintainer='Your Name', maintainer_email='your.email@example.com', description='Example ROS 2 package for robot control', license='Apache-2.0', tests_require=['pytest'], entry_points={ 'console_scripts': [ 'my_publisher = my_robot_package.my_publisher:main', 'my_subscriber = my_robot_package.my_subscriber:main', ], }, )"
 },
 {
  "chapter": "Week 3",
  "week": 3,
  "title": "ROS 2 Architecture and Core Concepts: Nodes and Topics",
  "heading": "Launch Files for Node Management",
  "url": "/docs/week3/ros2-nodes-topics",
  "text": "Launch files allow you to start multiple nodes with a single command: from launch import LaunchDescription from launch.actions import DeclareLaunchArgument from launch.substitutions import LaunchConfiguration from launch_ros.actions import Node def generate_launch_description(): return LaunchDescription([ # Declare launch arguments DeclareLaunchArgument( 'use_sim_time', default_value='false', description='Use simulation clock if true' ), # Launch publisher node Node( package='my_robot_package', executable='my_publisher', name='publisher_node', parameters=[ {'use_sim_time': LaunchConfiguration('use_sim_time')} ], output='screen' ), # Launch subscriber node Node( package='my_robot_package', executable='my_subscriber', name='subscriber_node', parameters=[ {'use_sim_time': LaunchConfiguration('use_sim_time')} ], output='screen' ) ])"
 },
 {
  "chapter": "Week 3",
  "week": 3,
  "title": "ROS 2 Architecture and Core Concepts: Nodes and Topics",
  "heading": "Weekly Hands-On Exercise",
  "url": "/docs/week3/ros2-nodes-topics",
  "text": "Create a complete ROS 2 system that demonstrates nodes and topics: 1. Create a ROS 2 package with publisher and subscriber nodes 2. Implement a sensor publisher that simulates LiDAR data 3. Create a subscriber that processes the sensor data to detect obstacles 4. Add a second publisher that sends velocity commands based on obstacle detection 5. Use launch files to start all nodes simultaneously"
 },
 {
  "chapter": "Week 3",
  "week": 3,
  "title": "ROS 2 Architecture and Core Concepts: Nodes and Topics",
  "heading": "Review Questions",
  "url": "/docs/week3/ros2-nodes-topics",
  "text": "1. What is the difference between ROS 1 and ROS 2 architecture? 2. How do Quality of Service settings affect communication in ROS 2? 3. What are the advantages of using topics for robot communication? 4. How do launch files simplify node management in complex systems?"
 },
 {
  "chapter": "Week 3",
  "week": 3,
  "title": "ROS 2 Architecture and Core Concepts: Nodes and Topics",
  "heading": "Check Your Understanding",
  "url": "/docs/week3/ros2-nodes-topics",
  "text": "<Quiz quizId=\"ros2-intro\" questions={ROS2_QUIZZES['ros2-intro'].questions} /> <Quiz quizId=\"ros2-topics\" questions={ROS2_QUIZZES['ros2-topics'].questions} />"
 },
 {
  "chapter": "Week 3",
  "week": 3,
  "title": "ROS 2 Architecture and Core Concepts: Nodes and Topics",
  "heading": "Further Reading",
  "url": "/docs/week3/ros2-nodes-topics",
  "text": "- [ROS 2 Documentation](https://docs.ros.org/en/humble/) - \"Programming Robots with ROS\" by Morgan Quigley - \"A Gentle Introduction to ROS\" by Jason M. O'Kane"
 },
 {
  "chapter": "Week 4",
  "week": 4,
  "title": "ROS 2 Services and Actions",
  "heading": "",
  "url": "/docs/week4/ros2-services-actions",
  "text": "This chapter explores advanced communication patterns in ROS 2: services for synchronous request-response communication and actions for goal-oriented, long-running tasks."
 },
 {
  "chapter": "Week 4",
  "week": 4,
  "title": "ROS 2 Services and Actions",
  "heading": "Learning Objectives",
  "url": "/docs/week4/ros2-services-actions",
  "text": "By the end of this week, you will be able to: - Implement ROS 2 services for synchronous communication - Create and use actions for goal-oriented tasks - Understand when to use services vs actions vs topics - Handle feedback and result messages in actions - Build complex robotic behaviors using action servers"
 },
 {
  "chapter": "Week 4",
  "week": 4,
  "title": "ROS 2 Services and Actions",
  "heading": "Introduction to Services",
  "url": "/docs/week4/ros2-services-actions",
  "text": "Services provide a request-response communication pattern where a service client sends a request and waits for a response from a service server. This is synchronous communication that blocks until a response is received."
 },
 {
  "chapter": "Week 4",
  "week": 4,
  "title": "ROS 2 Services and Actions",
  "heading": "Service Definition",
  "url": "/docs/week4/ros2-services-actions",
  "text": "Services are defined using `.srv` files that specify the request and response types: string name int32 age --- bool success string message"
 },
 {
  "chapter": "Week 4",
  "week": 4,
  "title": "ROS 2 Services and Actions",
  "heading": "Service Server Implementation",
  "url": "/docs/week4/ros2-services-actions",
  "text": "from rclpy.node import Node from example_interfaces.srv import AddTwoInts class MinimalService(Node): def __init__(self): super().__init__('minimal_service') self.srv = self.create_service(AddTwoInts, 'add_two_ints', self.add_two_ints_callback) def add_two_ints_callback(self, request, response): response.sum = request.a + request.b self.get_logger().info(f'Returning {request.a} + {request.b} = {response.sum}') return response def main(): rclpy.init() minimal_service = MinimalService() rclpy.spin(minimal_service) rclpy.shutdown() if __name__ == '__main__': main()"
 },
 {
  "chapter": "Week 4",
  "week": 4,
  "title": "ROS 2 Services and Actions",
  "heading": "Service Client Implementation",
  "url": "/docs/week4/ros2-services-actions",
  "text": "from rclpy.node import Node from example_interfaces.srv import AddTwoInts class MinimalClient(Node): def __init__(self): super().__init__('minimal_client') self.cli = self.create_client(AddTwoInts, 'add_two_ints') while not self.cli.wait_for_service(timeout_sec=1.0): self.get_logger().info('Service not available, waiting again...') self.req = AddTwoInts.Request() def send_request(self, a, b): self.req.a = a self.req.b = b self.future = self.cli.call_async(self.req) rclpy.spin_until_future_complete(self, self.future) return self.future.result() def main(): rclpy.init() minimal_client = MinimalClient() response = minimal_client.send_request(1, 2) minimal_client.get_logger().info(f'Result: {response.sum}') rclpy.shutdown() if __name__ == '__main__': main()"
 },
 {
  "chapter": "Week 4",
  "week": 4,
  "title": "ROS 2 Services and Actions",
  "heading": "Custom Service Definition",
  "url": "/docs/week4/ros2-services-actions",
  "text": "Let's create a custom service for robot navigation: from rclpy.node import Node from geometry_msgs.msg import Point from std_msgs.msg import Bool from my_robot_interfaces.srv import NavigateTo  # Custom service class NavigationService(Node): def __init__(self): super().__init__('navigation_service') self.srv = self.create_service( NavigateTo, 'navigate_to', self.navigate_to_callback ) # Publishers for navigation status self.status_pub = self.create_publisher(Bool, 'navigation_active', 10) self.target_pub = self.create_publisher(Point, 'navigation_target', 10) # Simulate robot position self.current_position = Point(x=0.0, y=0.0, z=0.0) def navigate_to_callback(self, request, response): \"\"\"Handle navigation request\"\"\" target = request.target_point # Publish navigation status status_msg = Bool() status_msg.data = True self.status_pub.publish(status_msg) # Publish target self.target_pub.publish(target) # Simulate navigation process distance = self.calculate_distance(self.current_position, target) # In a real implementation, this would involve path planning and execution self.get_logger().info(f'Navigating to ({target.x}, {target.y})')"
 },
 {
  "chapter": "Week 4",
  "week": 4,
  "title": "ROS 2 Services and Actions",
  "heading": "Custom Service Definition",
  "url": "/docs/week4/ros2-services-actions",
  "text": "= self.calculate_distance(self.current_position, target) # In a real implementation, this would involve path planning and execution self.get_logger().info(f'Navigating to ({target.x}, {target.y})') # Update current position (simulation) self.current_position = target # Set response response.success = True response.message = f'Reached target ({target.x}, {target.y})' response.distance_traveled = distance # Publish completion status status_msg.data = False self.status_pub.publish(status_msg) return response def calculate_distance(self, point1, point2): \"\"\"Calculate Euclidean distance between two points\"\"\" dx = point2.x - point1.x dy = point2.y - point1.y dz = point2.z - point1.z return (dx*dx + dy*dy + dz*dz)**0.5 def main(): rclpy.init() nav_service = NavigationService() try: rclpy.spin(nav_service) except KeyboardInterrupt: pass finally: nav_service.destroy_node() rclpy.shutdown() if __name__ == '__main__': main()"
 },
 {
  "chapter": "Week 4",
  "week": 4,
  "title": "ROS 2 Services and Actions",
  "heading": "Introduction to Actions",
  "url": "/docs/week4/ros2-services-actions",
  "text": "Actions are used for long-running tasks that may take significant time to complete. They provide goal, feedback, and result mechanisms, making them ideal for navigation, manipulation, and other complex tasks."
 },
 {
  "chapter": "Week 4",
  "week": 4,
  "title": "ROS 2 Services and Actions",
  "heading": "Action Definition",
  "url": "/docs/week4/ros2-services-actions",
  "text": "Actions are defined using `.action` files with three parts: int32 order --- int32[] sequence string result --- int32[] sequence"
 },
 {
  "chapter": "Week 4",
  "week": 4,
  "title": "ROS 2 Services and Actions",
  "heading": "Action Server Implementation",
  "url": "/docs/week4/ros2-services-actions",
  "text": "from rclpy.action import ActionServer from rclpy.node import Node from example_interfaces.action import Fibonacci class FibonacciActionServer(Node): def __init__(self): super().__init__('fibonacci_action_server') self._action_server = ActionServer( self, Fibonacci, 'fibonacci', self.execute_callback) def execute_callback(self, goal_handle): self.get_logger().info('Executing goal...') feedback_msg = Fibonacci.Feedback() feedback_msg.sequence = [0, 1] for i in range(1, goal_handle.request.order): if goal_handle.is_cancel_requested: goal_handle.canceled() self.get_logger().info('Goal canceled') return Fibonacci.Result() feedback_msg.sequence.append( feedback_msg.sequence[i] + feedback_msg.sequence[i-1]) goal_handle.publish_feedback(feedback_msg) goal_handle.succeed() result = Fibonacci.Result() result.sequence = feedback_msg.sequence return result def main(): rclpy.init() fibonacci_action_server = FibonacciActionServer() rclpy.spin(fibonacci_action_server) fibonacci_action_server.destroy_node() rclpy.shutdown() if __name__ == '__main__': main()"
 },
 {
  "chapter": "Week 4",
  "week": 4,
  "title": "ROS 2 Services and Actions",
  "heading": "Action Client Implementation",
  "url": "/docs/week4/ros2-services-actions",
  "text": "from rclpy.action import ActionClient from rclpy.node import Node from example_interfaces.action import Fibonacci class FibonacciActionClient(Node): def __init__(self): super().__init__('fibonacci_action_client') self._action_client = ActionClient( self, Fibonacci, 'fibonacci') def send_goal(self, order): goal_msg = Fibonacci.Goal() goal_msg.order = order self._action_client.wait_for_server() self._send_goal_future = self._action_client.send_goal_async( goal_msg, feedback_callback=self.feedback_callback) self._send_goal_future.add_done_callback(self.goal_response_callback) def goal_response_callback(self, future): goal_handle = future.result() if not goal_handle.accepted: self.get_logger().info('Goal rejected') return self.get_logger().info('Goal accepted') self._get_result_future = goal_handle.get_result_async() self._get_result_future.add_done_callback(self.get_result_callback) def feedback_callback(self, feedback_msg): feedback = feedback_msg.feedback self.get_logger().info(f'Received feedback: {feedback.sequence}') def get_result_callback(self, future): result = future.result().result self.get_logger().info(f'Result: {result.sequence}') rclpy.shutdown()"
 },
 {
  "chapter": "Week 4",
  "week": 4,
  "title": "ROS 2 Services and Actions",
  "heading": "Action Client Implementation",
  "url": "/docs/week4/ros2-services-actions",
  "text": "feedback: {feedback.sequence}') def get_result_callback(self, future): result = future.result().result self.get_logger().info(f'Result: {result.sequence}') rclpy.shutdown() def main(): rclpy.init() action_client = FibonacciActionClient() action_client.send_goal(10) rclpy.spin(action_client) if __name__ == '__main__': main()"
 },
 {
  "chapter": "Week 4",
  "week": 4,
  "title": "ROS 2 Services and Actions",
  "heading": "Navigation Action Server",
  "url": "/docs/week4/ros2-services-actions",
  "text": "from rclpy.action import ActionServer, CancelResponse, GoalResponse from rclpy.node import Node from rclpy.callback_groups import ReentrantCallbackGroup from rclpy.executors import MultiThreadedExecutor from nav2_msgs.action import NavigateToPose from geometry_msgs.msg import PoseStamped from tf2_ros import TransformException from tf2_ros.buffer import Buffer from tf2_ros.transform_listener import TransformListener class NavigationActionServer(Node): def __init__(self): super().__init__('navigation_action_server') # TF2 for coordinate transformations self.tf_buffer = Buffer() self.tf_listener = TransformListener(self.tf_buffer, self) # Action server self._action_server = ActionServer( self, NavigateToPose, 'navigate_to_pose', execute_callback=self.execute_navigate_to_pose, callback_group=ReentrantCallbackGroup(), goal_callback=self.goal_callback, cancel_callback=self.cancel_callback ) # Robot state self.current_pose = None self.navigation_active = False def goal_callback(self, goal_request): \"\"\"Accept or reject navigation goal\"\"\" self.get_logger().info(f'Received navigation goal: {goal_request.pose.pose}')"
 },
 {
  "chapter": "Week 4",
  "week": 4,
  "title": "ROS 2 Services and Actions",
  "heading": "Navigation Action Server",
  "url": "/docs/week4/ros2-services-actions",
  "text": "= None self.navigation_active = False def goal_callback(self, goal_request): \"\"\"Accept or reject navigation goal\"\"\" self.get_logger().info(f'Received navigation goal: {goal_request.pose.pose}') # Check if navigation is already active if self.navigation_active: self.get_logger().info('Navigation already active, rejecting new goal') return GoalResponse.REJECT # Validate goal (simple check for now) if self.is_valid_goal(goal_request.pose): return GoalResponse.ACCEPT else: return GoalResponse.REJECT def cancel_callback(self, goal_handle): \"\"\"Accept or reject navigation cancellation\"\"\" self.get_logger().info('Received cancel request') return CancelResponse.ACCEPT def is_valid_goal(self, pose): \"\"\"Validate if the goal pose is reachable\"\"\" # In a real implementation, check if goal is in valid map area # and not in obstacle space return True def execute_navigate_to_pose(self, goal_handle): \"\"\"Execute navigation action\"\"\" self.get_logger().info('Starting navigation task') # Set navigation active self.navigation_active = True # Get goal pose goal_pose = goal_handle.request.pose target_x = goal_pose.pose.position.x target_y = goal_pose.pose.position.y"
 },
 {
  "chapter": "Week 4",
  "week": 4,
  "title": "ROS 2 Services and Actions",
  "heading": "Navigation Action Server",
  "url": "/docs/week4/ros2-services-actions",
  "text": "navigation task') # Set navigation active self.navigation_active = True # Get goal pose goal_pose = goal_handle.request.pose target_x = goal_pose.pose.position.x target_y = goal_pose.pose.position.y # Initialize feedback feedback_msg = NavigateToPose.Feedback() result = NavigateToPose.Result() try: while rclpy.ok(): # Check if goal was cancelled if goal_handle.is_cancel_requested: goal_handle.canceled() self.navigation_active = False result.result = result.CANCELED return result # Get current robot pose current_pose = self.get_current_pose() if current_pose is None: self.get_logger().warn('Cannot get current pose') continue # Calculate distance to goal distance = math.sqrt( (target_x - current_pose.position.x)**2 + (target_y - current_pose.position.y)**2 ) # Update feedback feedback_msg.current_pose = current_pose feedback_msg.distance_remaining = distance goal_handle.publish_feedback(feedback_msg) # Check if goal reached if distance < 0.5:  # 50cm tolerance self.get_logger().info('Goal reached successfully') goal_handle.succeed() self.navigation_active = False result.result = result.SUCCEEDED return result"
 },
 {
  "chapter": "Week 4",
  "week": 4,
  "title": "ROS 2 Services and Actions",
  "heading": "Navigation Action Server",
  "url": "/docs/week4/ros2-services-actions",
  "text": "reached if distance < 0.5:  # 50cm tolerance self.get_logger().info('Goal reached successfully') goal_handle.succeed() self.navigation_active = False result.result = result.SUCCEEDED return result # Simulate navigation progress (in real system, this would control the robot) self.navigate_towards_goal(current_pose, goal_pose) # Sleep to control loop rate self.get_clock().sleep_for(rclpy.duration.Duration(seconds=0.1)) except Exception as e: self.get_logger().error(f'Navigation failed: {str(e)}') goal_handle.abort() self.navigation_active = False result.result = result.FAILED return result def get_current_pose(self): \"\"\"Get current robot pose from TF tree\"\"\" try: transform = self.tf_buffer.lookup_transform( 'map', 'base_link', rclpy.time.Time()) pose = PoseStamped() pose.header.frame_id = 'map' pose.pose.position.x = transform.transform.translation.x pose.pose.position.y = transform.transform.translation.y pose.pose.position.z = transform.transform.translation.z pose.pose.orientation = transform.transform.rotation return pose.pose except TransformException as ex: self.get_logger().warn(f'Could not transform: {ex}') return None"
 },
 {
  "chapter": "Week 4",
  "week": 4,
  "title": "ROS 2 Services and Actions",
  "heading": "Navigation Action Server",
  "url": "/docs/week4/ros2-services-actions",
  "text": "pose.pose.orientation = transform.transform.rotation return pose.pose except TransformException as ex: self.get_logger().warn(f'Could not transform: {ex}') return None def navigate_towards_goal(self, current_pose, goal_pose): \"\"\"Simulate navigation towards goal\"\"\" # In a real implementation, this would send velocity commands # to move the robot towards the goal pass def main(): rclpy.init() nav_server = NavigationActionServer() try: executor = MultiThreadedExecutor() executor.add_node(nav_server) executor.spin() except KeyboardInterrupt: pass finally: nav_server.destroy_node() rclpy.shutdown() if __name__ == '__main__': main()"
 },
 {
  "chapter": "Week 4",
  "week": 4,
  "title": "ROS 2 Services and Actions",
  "heading": "When to Use Each Communication Pattern",
  "url": "/docs/week4/ros2-services-actions",
  "text": "| Pattern | Use Case | Characteristics | |---------|----------|-----------------| | Topics | Continuous data streams | Asynchronous, broadcast, no acknowledgment | | Services | Simple request-response | Synchronous, blocking, request-reply | | Actions | Long-running goal-oriented tasks | Asynchronous with feedback, cancelable, progress reporting |"
 },
 {
  "chapter": "Week 4",
  "week": 4,
  "title": "ROS 2 Services and Actions",
  "heading": "Decision Matrix",
  "url": "/docs/week4/ros2-services-actions",
  "text": "Use **topics** when: - Streaming sensor data continuously - Broadcasting status information - Publishing control commands at high frequency - Multiple subscribers need the same data Use **services** when: - Need immediate response to a query - Operation is relatively quick (< 1 second) - Simple request-response pattern suffices - Synchronous behavior is acceptable Use **actions** when: - Task takes significant time to complete - Need to provide feedback during execution - Want to allow cancellation - Need to report results upon completion"
 },
 {
  "chapter": "Week 4",
  "week": 4,
  "title": "ROS 2 Services and Actions",
  "heading": "Parameter Integration with Services and Actions",
  "url": "/docs/week4/ros2-services-actions",
  "text": "from rclpy.node import Node from rclpy.parameter import Parameter from rcl_interfaces.msg import ParameterDescriptor from rcl_interfaces.srv import SetParameters class ParameterizedActionServer(Node): def __init__(self): super().__init__('parameterized_action_server') # Declare parameters with descriptors self.declare_parameter( 'navigation_speed', 0.5, ParameterDescriptor(description='Maximum navigation speed (m/s)') ) self.declare_parameter( 'safety_distance', 0.5, ParameterDescriptor(description='Minimum safety distance to obstacles (m)') ) # Dynamic parameter callback self.add_on_set_parameters_callback(self.parameter_callback) def parameter_callback(self, params): \"\"\"Handle parameter changes\"\"\" for param in params: if param.name == 'navigation_speed': if param.value > 2.0: return SetParametersResult(successful=False, reason='Speed too high') elif param.name == 'safety_distance': if param.value < 0.1: return SetParametersResult(successful=False, reason='Safety distance too small') return SetParametersResult(successful=True)"
 },
 {
  "chapter": "Week 4",
  "week": 4,
  "title": "ROS 2 Services and Actions",
  "heading": "Weekly Hands-On Exercise",
  "url": "/docs/week4/ros2-services-actions",
  "text": "Create a complete robotic system using services and actions: 1. Implement a service that accepts waypoints and plans a path 2. Create an action server for executing navigation tasks 3. Build a client that sends navigation goals and monitors progress 4. Add parameter integration to configure navigation behavior 5. Test the system with different goal configurations"
 },
 {
  "chapter": "Week 4",
  "week": 4,
  "title": "ROS 2 Services and Actions",
  "heading": "Review Questions",
  "url": "/docs/week4/ros2-services-actions",
  "text": "1. What is the main difference between services and actions in ROS 2? 2. When would you use an action instead of a service? 3. How do actions handle long-running tasks with feedback? 4. What are the advantages of using parameters with services and actions?"
 },
 {
  "chapter": "Week 4",
  "week": 4,
  "title": "ROS 2 Services and Actions",
  "heading": "Check Your Understanding",
  "url": "/docs/week4/ros2-services-actions",
  "text": "<Quiz quizId=\"ros2-services\" questions={ROS2_QUIZZES['ros2-services'].questions} />"
 },
 {
  "chapter": "Week 4",
  "week": 4,
  "title": "ROS 2 Services and Actions",
  "heading": "Further Reading",
  "url": "/docs/week4/ros2-services-actions",
  "text": "- [ROS 2 Actions Documentation](https://docs.ros.org/en/humble/Tutorials/Actions/Creating-an-Action.html) - \"Programming Robots with ROS\" by Morgan Quigley - \"Effective Robotics Programming with ROS\" by Anil Mahtani"
 },
 {
  "chapter": "Week 5",
  "week": 5,
  "title": "Advanced ROS 2 Concepts: Launch Files, Parameters, and Lifecycle Nodes",
  "heading": "",
  "url": "/docs/week5/ros2-fundamentals-advanced",
  "text": "This chapter covers advanced ROS 2 concepts including launch files for system management, parameter systems for configuration, and lifecycle nodes for complex state management in robotic systems."
 },
 {
  "chapter": "Week 5",
  "week": 5,
  "title": "Advanced ROS 2 Concepts: Launch Files, Parameters, and Lifecycle Nodes",
  "heading": "Learning Objectives",
  "url": "/docs/week5/ros2-fundamentals-advanced",
  "text": "By the end of this week, you will be able to: - Create and use complex launch files for system management - Implement parameter systems for runtime configuration - Design and implement lifecycle nodes for complex state management - Optimize ROS 2 systems for performance and reliability - Debug complex ROS 2 systems with advanced tools"
 },
 {
  "chapter": "Week 5",
  "week": 5,
  "title": "Advanced ROS 2 Concepts: Launch Files, Parameters, and Lifecycle Nodes",
  "heading": "Advanced Launch Files",
  "url": "/docs/week5/ros2-fundamentals-advanced",
  "text": "Launch files provide a powerful way to manage complex robot systems by starting multiple nodes with specific configurations simultaneously."
 },
 {
  "chapter": "Week 5",
  "week": 5,
  "title": "Advanced ROS 2 Concepts: Launch Files, Parameters, and Lifecycle Nodes",
  "heading": "Basic Launch File Structure",
  "url": "/docs/week5/ros2-fundamentals-advanced",
  "text": "from launch import LaunchDescription from launch.actions import DeclareLaunchArgument, RegisterEventHandler from launch.conditions import IfCondition from launch.event_handlers import OnProcessStart from launch.events import matches_action from launch.substitutions import LaunchConfiguration, PathJoinSubstitution from launch_ros.actions import Node, LifecycleNode, ComposableNodeContainer from launch_ros.descriptions import ComposableNode from launch_ros.substitutions import FindPackageShare def generate_launch_description(): # Declare launch arguments use_sim_time = LaunchConfiguration('use_sim_time') robot_name = LaunchConfiguration('robot_name') declare_use_sim_time_arg = DeclareLaunchArgument( 'use_sim_time', default_value='false', description='Use simulation (Gazebo) clock if true' ) declare_robot_name_arg = DeclareLaunchArgument( 'robot_name', default_value='my_robot', description='Name of the robot' )"
 },
 {
  "chapter": "Week 5",
  "week": 5,
  "title": "Advanced ROS 2 Concepts: Launch Files, Parameters, and Lifecycle Nodes",
  "heading": "Basic Launch File Structure",
  "url": "/docs/week5/ros2-fundamentals-advanced",
  "text": "default_value='false', description='Use simulation (Gazebo) clock if true' ) declare_robot_name_arg = DeclareLaunchArgument( 'robot_name', default_value='my_robot', description='Name of the robot' ) # Create nodes robot_state_publisher_node = Node( package='robot_state_publisher', executable='robot_state_publisher', name='robot_state_publisher', parameters=[ {'use_sim_time': use_sim_time}, PathJoinSubstitution([FindPackageShare('my_robot_description'), 'config', 'robot_params.yaml']) ], remappings=[ ('/tf', 'tf'), ('/tf_static', 'tf_static') ] ) joint_state_publisher_node = Node( package='joint_state_publisher', executable='joint_state_publisher', name='joint_state_publisher', parameters=[{'use_sim_time': use_sim_time}], condition=IfCondition(use_sim_time)  # Only start if using sim time ) return LaunchDescription([ declare_use_sim_time_arg, declare_robot_name_arg, robot_state_publisher_node, joint_state_publisher_node, ])"
 },
 {
  "chapter": "Week 5",
  "week": 5,
  "title": "Advanced ROS 2 Concepts: Launch Files, Parameters, and Lifecycle Nodes",
  "heading": "Conditional Launch with Events",
  "url": "/docs/week5/ros2-fundamentals-advanced",
  "text": "from launch import LaunchDescription from launch.actions import ( DeclareLaunchArgument, OpaqueFunction, RegisterEventHandler, TimerAction ) from launch.conditions import IfCondition from launch.event_handlers import OnProcessStart, OnProcessIO from launch.events import Shutdown from launch.substitutions import LaunchConfiguration from launch_ros.actions import Node def launch_setup(context, *args, **kwargs): \"\"\"Function to create launch description based on arguments\"\"\" use_sim_time = LaunchConfiguration('use_sim_time').perform(context) debug_mode = LaunchConfiguration('debug').perform(context) # Conditional node creation nodes = [] # Always start the main robot controller robot_controller = Node( package='my_robot_control', executable='robot_controller', name='robot_controller', parameters=[ {'use_sim_time': use_sim_time == 'true'}, {'debug_mode': debug_mode == 'true'} ] ) nodes.append(robot_controller) # Add debugging tools only in debug mode if debug_mode == 'true': debug_node = Node( package='my_robot_debug', executable='debug_monitor', name='debug_monitor', parameters=[{'use_sim_time': use_sim_time == 'true'}] ) nodes.append(debug_node) return nodes"
 },
 {
  "chapter": "Week 5",
  "week": 5,
  "title": "Advanced ROS 2 Concepts: Launch Files, Parameters, and Lifecycle Nodes",
  "heading": "Conditional Launch with Events",
  "url": "/docs/week5/ros2-fundamentals-advanced",
  "text": "== 'true': debug_node = Node( package='my_robot_debug', executable='debug_monitor', name='debug_monitor', parameters=[{'use_sim_time': use_sim_time == 'true'}] ) nodes.append(debug_node) return nodes def generate_launch_description(): # Declare launch arguments declare_use_sim_time_arg = DeclareLaunchArgument( 'use_sim_time', default_value='false', description='Use simulation clock if true' ) declare_debug_arg = DeclareLaunchArgument( 'debug', default_value='false', description='Enable debug mode' ) # Create launch description with conditional nodes opaque_function = OpaqueFunction(function=launch_setup) return LaunchDescription([ declare_use_sim_time_arg, declare_debug_arg, opaque_function, ])"
 },
 {
  "chapter": "Week 5",
  "week": 5,
  "title": "Advanced ROS 2 Concepts: Launch Files, Parameters, and Lifecycle Nodes",
  "heading": "Composable Nodes (Components)",
  "url": "/docs/week5/ros2-fundamentals-advanced",
  "text": "Composable nodes allow multiple nodes to run in the same process, reducing communication overhead: from launch import LaunchDescription from launch_ros.actions import ComposableNodeContainer from launch_ros.descriptions import ComposableNode"
 },
 {
  "chapter": "Week 5",
  "week": 5,
  "title": "Advanced ROS 2 Concepts: Launch Files, Parameters, and Lifecycle Nodes",
  "heading": "Composable Nodes (Components)",
  "url": "/docs/week5/ros2-fundamentals-advanced",
  "text": "in the same process, reducing communication overhead: from launch import LaunchDescription from launch_ros.actions import ComposableNodeContainer from launch_ros.descriptions import ComposableNode def generate_launch_description(): # Create a container for composable nodes container = ComposableNodeContainer( name='image_processing_container', namespace='', package='rclcpp_components', executable='component_container', composable_node_descriptions=[ ComposableNode( package='image_proc', plugin='image_proc::RectifyNode', name='rectify_node', parameters=[{'use_sim_time': True}], remappings=[ ('image', '/camera/image_raw'), ('camera_info', '/camera/camera_info'), ('image_rect', '/camera/image_rect') ] ), ComposableNode( package='cv_bridge', plugin='cv_bridge::CvtColorNode', name='cvt_color_node', parameters=[{'use_sim_time': True}], remappings=[ ('image_raw', '/camera/image_rect'), ('image', '/camera/image_bgr') ] ), ComposableNode( package='my_vision_package', plugin='my_vision_package::ObjectDetectionNode', name='object_detection_node', parameters=[{'use_sim_time': True}], remappings=[ ('image', '/camera/image_bgr'), ('detections', '/camera/detections') ] ) ], output='screen' )"
 },
 {
  "chapter": "Week 5",
  "week": 5,
  "title": "Advanced ROS 2 Concepts: Launch Files, Parameters, and Lifecycle Nodes",
  "heading": "Composable Nodes (Components)",
  "url": "/docs/week5/ros2-fundamentals-advanced",
  "text": "name='object_detection_node', parameters=[{'use_sim_time': True}], remappings=[ ('image', '/camera/image_bgr'), ('detections', '/camera/detections') ] ) ], output='screen' ) return LaunchDescription([container])"
 },
 {
  "chapter": "Week 5",
  "week": 5,
  "title": "Advanced ROS 2 Concepts: Launch Files, Parameters, and Lifecycle Nodes",
  "heading": "Parameter Declaration and Management",
  "url": "/docs/week5/ros2-fundamentals-advanced",
  "text": "from rclpy.node import Node from rclpy.parameter import Parameter from rcl_interfaces.msg import ParameterDescriptor, FloatingPointRange, IntegerRange from rcl_interfaces.srv import SetParameters class AdvancedParameterNode(Node): def __init__(self): super().__init__('advanced_parameter_node') # Declare parameters with descriptors and ranges self.declare_parameter( 'robot.radius', 0.3, ParameterDescriptor( description='Robot radius in meters', floating_point_range=[FloatingPointRange(from_value=0.1, to_value=2.0, step=0.01)] ) ) self.declare_parameter( 'navigation.max_speed', 1.0, ParameterDescriptor( description='Maximum navigation speed in m/s', floating_point_range=[FloatingPointRange(from_value=0.1, to_value=5.0, step=0.1)] ) ) self.declare_parameter( 'control.frequency', 50, ParameterDescriptor( description='Control loop frequency in Hz', integer_range=[IntegerRange(from_value=10, to_value=200, step=1)] ) ) # Declare parameter with different types self.declare_parameter('robot.name', 'my_robot') self.declare_parameter('robot.enabled', True) self.declare_parameter('robot.joint_names', ['joint1', 'joint2', 'joint3'])"
 },
 {
  "chapter": "Week 5",
  "week": 5,
  "title": "Advanced ROS 2 Concepts: Launch Files, Parameters, and Lifecycle Nodes",
  "heading": "Parameter Declaration and Management",
  "url": "/docs/week5/ros2-fundamentals-advanced",
  "text": "with different types self.declare_parameter('robot.name', 'my_robot') self.declare_parameter('robot.enabled', True) self.declare_parameter('robot.joint_names', ['joint1', 'joint2', 'joint3']) # Add callback for parameter changes self.add_on_set_parameters_callback(self.parameters_callback) # Timer to periodically check parameter changes self.param_check_timer = self.create_timer(1.0, self.check_parameters) def parameters_callback(self, parameters): \"\"\"Callback for parameter changes\"\"\" for param in parameters: if param.name == 'navigation.max_speed': if param.value > 3.0: return SetParametersResult( successful=False, reason='Speed too high for safe operation' ) elif param.name == 'robot.radius': if param.value < 0.05: return SetParametersResult( successful=False, reason='Robot radius too small' ) return SetParametersResult(successful=True) def check_parameters(self): \"\"\"Periodically check parameter values\"\"\" robot_radius = self.get_parameter('robot.radius').value max_speed = self.get_parameter('navigation.max_speed').value # Log changes or trigger actions based on parameter values if max_speed > 2.0: self.get_logger().warn('High speed mode enabled - ensure safe operation')"
 },
 {
  "chapter": "Week 5",
  "week": 5,
  "title": "Advanced ROS 2 Concepts: Launch Files, Parameters, and Lifecycle Nodes",
  "heading": "Parameter Declaration and Management",
  "url": "/docs/week5/ros2-fundamentals-advanced",
  "text": "# Log changes or trigger actions based on parameter values if max_speed > 2.0: self.get_logger().warn('High speed mode enabled - ensure safe operation') self.get_logger().info(f'Robot radius: {robot_radius}, Max speed: {max_speed}') def main(): rclpy.init() node = AdvancedParameterNode() try: rclpy.spin(node) except KeyboardInterrupt: pass finally: node.destroy_node() rclpy.shutdown() if __name__ == '__main__': main()"
 },
 {
  "chapter": "Week 5",
  "week": 5,
  "title": "Advanced ROS 2 Concepts: Launch Files, Parameters, and Lifecycle Nodes",
  "heading": "Parameter Files and Loading",
  "url": "/docs/week5/ros2-fundamentals-advanced",
  "text": "/**: ros__parameters: robot: radius: 0.3 height: 0.5 mass: 20.0 joint_limits: min_position: -3.14 max_position: 3.14 max_velocity: 2.0 max_effort: 100.0 navigation: max_speed: 1.0 min_distance: 0.5 inflation_radius: 0.8 planner_frequency: 5.0 controller_frequency: 20.0 control: kp: 1.0 ki: 0.1 kd: 0.05 frequency: 100 sensors: lidar: enabled: true range_min: 0.1 range_max: 30.0 scan_frequency: 10.0 camera: enabled: true resolution: [640, 480] fps: 30 from launch import LaunchDescription from launch.actions import DeclareLaunchArgument from launch.substitutions import LaunchConfiguration from launch_ros.actions import Node from launch_ros.substitutions import FindPackageShare from launch.substitutions import PathJoinSubstitution def generate_launch_description(): # Declare arguments params_file = LaunchConfiguration('params_file') declare_params_file_arg = DeclareLaunchArgument( 'params_file', default_value=PathJoinSubstitution([ FindPackageShare('my_robot_bringup'), 'config', 'my_robot_params.yaml' ]), description='Full path to params file' )"
 },
 {
  "chapter": "Week 5",
  "week": 5,
  "title": "Advanced ROS 2 Concepts: Launch Files, Parameters, and Lifecycle Nodes",
  "heading": "Parameter Files and Loading",
  "url": "/docs/week5/ros2-fundamentals-advanced",
  "text": "= DeclareLaunchArgument( 'params_file', default_value=PathJoinSubstitution([ FindPackageShare('my_robot_bringup'), 'config', 'my_robot_params.yaml' ]), description='Full path to params file' ) # Node with parameter file robot_controller = Node( package='my_robot_control', executable='robot_controller', name='robot_controller', parameters=[params_file], output='screen' ) return LaunchDescription([ declare_params_file_arg, robot_controller, ])"
 },
 {
  "chapter": "Week 5",
  "week": 5,
  "title": "Advanced ROS 2 Concepts: Launch Files, Parameters, and Lifecycle Nodes",
  "heading": "Lifecycle Nodes",
  "url": "/docs/week5/ros2-fundamentals-advanced",
  "text": "Lifecycle nodes provide a standardized way to manage node state through a well-defined lifecycle, which is crucial for complex robotic systems."
 },
 {
  "chapter": "Week 5",
  "week": 5,
  "title": "Advanced ROS 2 Concepts: Launch Files, Parameters, and Lifecycle Nodes",
  "heading": "Lifecycle Node Implementation",
  "url": "/docs/week5/ros2-fundamentals-advanced",
  "text": "from lifecycle_py import LifecycleNode from lifecycle_msgs.msg import Transition from lifecycle_msgs.srv import ChangeState, GetState from rclpy.node import Node from rclpy.lifecycle import LifecycleState, TransitionCallbackReturn class AdvancedLifecycleNode(LifecycleNode): def __init__(self): super().__init__('advanced_lifecycle_node') # Initialize variables self.data_buffer = [] self.is_processing = False self.get_logger().info('Lifecycle node initialized in unconfigured state') def on_configure(self, state: LifecycleState) -> TransitionCallbackReturn: \"\"\"Configure the node\"\"\" self.get_logger().info('Configuring node...') # Initialize resources self.data_buffer = [] self.is_processing = False # Create publishers, subscribers, timers self.pub = self.create_publisher(String, 'lifecycle_data', 10) self.timer = self.create_timer(1.0, self.timer_callback) self.get_logger().info('Node configured successfully') return TransitionCallbackReturn.SUCCESS def on_cleanup(self, state: LifecycleState) -> TransitionCallbackReturn: \"\"\"Clean up resources\"\"\" self.get_logger().info('Cleaning up node...')"
 },
 {
  "chapter": "Week 5",
  "week": 5,
  "title": "Advanced ROS 2 Concepts: Launch Files, Parameters, and Lifecycle Nodes",
  "heading": "Lifecycle Node Implementation",
  "url": "/docs/week5/ros2-fundamentals-advanced",
  "text": "successfully') return TransitionCallbackReturn.SUCCESS def on_cleanup(self, state: LifecycleState) -> TransitionCallbackReturn: \"\"\"Clean up resources\"\"\" self.get_logger().info('Cleaning up node...') # Destroy publishers, subscribers, timers self.destroy_publisher(self.pub) self.destroy_timer(self.timer) # Clear buffers self.data_buffer.clear() self.get_logger().info('Node cleaned up successfully') return TransitionCallbackReturn.SUCCESS def on_activate(self, state: LifecycleState) -> TransitionCallbackReturn: \"\"\"Activate the node\"\"\" self.get_logger().info('Activating node...') # Resume normal operation self.is_processing = True # Activate publishers and subscribers self.pub.on_activate() self.get_logger().info('Node activated successfully') return TransitionCallbackReturn.SUCCESS def on_deactivate(self, state: LifecycleState) -> TransitionCallbackReturn: \"\"\"Deactivate the node\"\"\" self.get_logger().info('Deactivating node...') # Pause normal operation self.is_processing = False # Deactivate publishers and subscribers self.pub.on_deactivate() self.get_logger().info('Node deactivated successfully') return TransitionCallbackReturn.SUCCESS"
 },
 {
  "chapter": "Week 5",
  "week": 5,
  "title": "Advanced ROS 2 Concepts: Launch Files, Parameters, and Lifecycle Nodes",
  "heading": "Lifecycle Node Implementation",
  "url": "/docs/week5/ros2-fundamentals-advanced",
  "text": "operation self.is_processing = False # Deactivate publishers and subscribers self.pub.on_deactivate() self.get_logger().info('Node deactivated successfully') return TransitionCallbackReturn.SUCCESS def on_shutdown(self, state: LifecycleState) -> TransitionCallbackReturn: \"\"\"Shutdown the node\"\"\" self.get_logger().info('Shutting down node...') # Perform final cleanup self.data_buffer.clear() self.get_logger().info('Node shutdown successfully') return TransitionCallbackReturn.SUCCESS def on_error(self, state: LifecycleState) -> TransitionCallbackReturn: \"\"\"Handle errors\"\"\" self.get_logger().error('Error state reached') # Attempt recovery or prepare for shutdown self.is_processing = False return TransitionCallbackReturn.SUCCESS def timer_callback(self): \"\"\"Timer callback for periodic processing\"\"\" if self.is_processing: # Simulate data processing data = f\"Lifecycle data at {time.time()}\" msg = String() msg.data = data self.pub.publish(msg) self.get_logger().info(f'Published: {data}') def main(): rclpy.init() node = AdvancedLifecycleNode()"
 },
 {
  "chapter": "Week 5",
  "week": 5,
  "title": "Advanced ROS 2 Concepts: Launch Files, Parameters, and Lifecycle Nodes",
  "heading": "Lifecycle Node Implementation",
  "url": "/docs/week5/ros2-fundamentals-advanced",
  "text": "data = f\"Lifecycle data at {time.time()}\" msg = String() msg.data = data self.pub.publish(msg) self.get_logger().info(f'Published: {data}') def main(): rclpy.init() node = AdvancedLifecycleNode() try: # Spin the node - it will remain in its current state rclpy.spin(node) except KeyboardInterrupt: pass finally: node.destroy_node() rclpy.shutdown() if __name__ == '__main__': main()"
 },
 {
  "chapter": "Week 5",
  "week": 5,
  "title": "Advanced ROS 2 Concepts: Launch Files, Parameters, and Lifecycle Nodes",
  "heading": "Managing Lifecycle Nodes",
  "url": "/docs/week5/ros2-fundamentals-advanced",
  "text": "from rclpy.node import Node from lifecycle_msgs.srv import ChangeState, GetState from lifecycle_msgs.msg import Transition from rclpy.callback_groups import MutuallyExclusiveCallbackGroup from rclpy.executors import MultiThreadedExecutor class LifecycleManager(Node): def __init__(self): super().__init__('lifecycle_manager') # Callback groups for managing service calls self.manager_callback_group = MutuallyExclusiveCallbackGroup() # Service clients for managing lifecycle nodes self.change_state_clients = {} self.get_state_clients = {} # List of managed nodes self.managed_nodes = [ 'robot_controller', 'navigation_server', 'perception_module' ] # Initialize clients for each managed node for node_name in self.managed_nodes: change_state_client = self.create_client( ChangeState, f'/{node_name}/change_state', callback_group=self.manager_callback_group ) get_state_client = self.create_client( GetState, f'/{node_name}/get_state', callback_group=self.manager_callback_group ) self.change_state_clients[node_name] = change_state_client self.get_state_clients[node_name] = get_state_client"
 },
 {
  "chapter": "Week 5",
  "week": 5,
  "title": "Advanced ROS 2 Concepts: Launch Files, Parameters, and Lifecycle Nodes",
  "heading": "Managing Lifecycle Nodes",
  "url": "/docs/week5/ros2-fundamentals-advanced",
  "text": "GetState, f'/{node_name}/get_state', callback_group=self.manager_callback_group ) self.change_state_clients[node_name] = change_state_client self.get_state_clients[node_name] = get_state_client # Wait for services to be available while not change_state_client.wait_for_service(timeout_sec=1.0): self.get_logger().info(f'Waiting for {node_name}/change_state service...') while not get_state_client.wait_for_service(timeout_sec=1.0): self.get_logger().info(f'Waiting for {node_name}/get_state service...') # Timer to periodically check node states self.state_check_timer = self.create_timer(5.0, self.check_all_states) def change_node_state(self, node_name: str, transition_id: int) -> bool: \"\"\"Change the state of a lifecycle node\"\"\" client = self.change_state_clients[node_name] request = ChangeState.Request() request.transition.id = transition_id future = client.call_async(request) # Wait for response rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)"
 },
 {
  "chapter": "Week 5",
  "week": 5,
  "title": "Advanced ROS 2 Concepts: Launch Files, Parameters, and Lifecycle Nodes",
  "heading": "Managing Lifecycle Nodes",
  "url": "/docs/week5/ros2-fundamentals-advanced",
  "text": "request = ChangeState.Request() request.transition.id = transition_id future = client.call_async(request) # Wait for response rclpy.spin_until_future_complete(self, future, timeout_sec=5.0) if future.result() is not None: response = future.result() success = response.success if success: self.get_logger().info(f'Successfully changed {node_name} state') else: self.get_logger().error(f'Failed to change {node_name} state: {response.error_message}') return success else: self.get_logger().error(f'Timeout waiting for {node_name} state change response') return False def get_node_state(self, node_name: str) -> str: \"\"\"Get the current state of a lifecycle node\"\"\" client = self.get_state_clients[node_name] request = GetState.Request() future = client.call_async(request) # Wait for response rclpy.spin_until_future_complete(self, future, timeout_sec=5.0) if future.result() is not None: response = future.result() state_id = response.current_state.id state_label = self.get_state_label(state_id) return state_label else: self.get_logger().error(f'Timeout waiting for {node_name} state response') return 'UNKNOWN'"
 },
 {
  "chapter": "Week 5",
  "week": 5,
  "title": "Advanced ROS 2 Concepts: Launch Files, Parameters, and Lifecycle Nodes",
  "heading": "Managing Lifecycle Nodes",
  "url": "/docs/week5/ros2-fundamentals-advanced",
  "text": "state_id = response.current_state.id state_label = self.get_state_label(state_id) return state_label else: self.get_logger().error(f'Timeout waiting for {node_name} state response') return 'UNKNOWN' def get_state_label(self, state_id: int) -> str: \"\"\"Convert state ID to human-readable label\"\"\" state_labels = { 0: 'UNCONFIGURED', 1: 'INACTIVE', 2: 'ACTIVE', 3: 'FINALIZED' } return state_labels.get(state_id, f'UNKNOWN({state_id})') def check_all_states(self): \"\"\"Check the state of all managed nodes\"\"\" for node_name in self.managed_nodes: state = self.get_node_state(node_name) self.get_logger().info(f'{node_name} is in state: {state}') def startup_sequence(self): \"\"\"Execute startup sequence for all nodes\"\"\" self.get_logger().info('Starting up all managed nodes...') # Configure all nodes for node_name in self.managed_nodes: self.get_logger().info(f'Configuring {node_name}...') if self.change_node_state(node_name, Transition.TRANSITION_CONFIGURE): self.get_logger().info(f'Successfully configured {node_name}') else: self.get_logger().error(f'Failed to configure {node_name}')"
 },
 {
  "chapter": "Week 5",
  "week": 5,
  "title": "Advanced ROS 2 Concepts: Launch Files, Parameters, and Lifecycle Nodes",
  "heading": "Managing Lifecycle Nodes",
  "url": "/docs/week5/ros2-fundamentals-advanced",
  "text": "if self.change_node_state(node_name, Transition.TRANSITION_CONFIGURE): self.get_logger().info(f'Successfully configured {node_name}') else: self.get_logger().error(f'Failed to configure {node_name}') # Activate all nodes for node_name in self.managed_nodes: self.get_logger().info(f'Activating {node_name}...') if self.change_node_state(node_name, Transition.TRANSITION_ACTIVATE): self.get_logger().info(f'Successfully activated {node_name}') else: self.get_logger().error(f'Failed to activate {node_name}') def main(): rclpy.init() manager = LifecycleManager() # Execute startup sequence manager.startup_sequence() try: rclpy.spin(manager) except KeyboardInterrupt: pass finally: manager.destroy_node() rclpy.shutdown() if __name__ == '__main__': main()"
 },
 {
  "chapter": "Week 5",
  "week": 5,
  "title": "Advanced ROS 2 Concepts: Launch Files, Parameters, and Lifecycle Nodes",
  "heading": "Efficient Message Handling",
  "url": "/docs/week5/ros2-fundamentals-advanced",
  "text": "from rclpy.node import Node from sensor_msgs.msg import LaserScan from rclpy.qos import QoSProfile, QoSHistoryPolicy, QoSReliabilityPolicy, QoSDurabilityPolicy from collections import deque class OptimizedNode(Node): def __init__(self): super().__init__('optimized_node') # Use appropriate QoS for performance qos_profile = QoSProfile( history=QoSHistoryPolicy.KEEP_LAST, depth=1,  # Only keep the latest message to reduce memory usage reliability=QoSReliabilityPolicy.BEST_EFFORT,  # Use best effort for sensor data durability=QoSDurabilityPolicy.VOLATILE ) # Create subscription with optimized QoS self.subscription = self.create_subscription( LaserScan, 'scan', self.scan_callback, qos_profile ) # Use deque for efficient data structure operations self.scan_buffer = deque(maxlen=10)  # Only keep last 10 scans self.processing_times = deque(maxlen=100)  # Track performance # Timer for periodic processing self.processing_timer = self.create_timer(0.1, self.process_scan_data) self.last_process_time = time.time() def scan_callback(self, msg): \"\"\"Efficient callback that minimizes processing time\"\"\" # Add to buffer immediately, process later self.scan_buffer.append(msg)"
 },
 {
  "chapter": "Week 5",
  "week": 5,
  "title": "Advanced ROS 2 Concepts: Launch Files, Parameters, and Lifecycle Nodes",
  "heading": "Efficient Message Handling",
  "url": "/docs/week5/ros2-fundamentals-advanced",
  "text": "self.last_process_time = time.time() def scan_callback(self, msg): \"\"\"Efficient callback that minimizes processing time\"\"\" # Add to buffer immediately, process later self.scan_buffer.append(msg) # Minimal processing in callback current_time = time.time() processing_time = current_time - self.last_process_time self.processing_times.append(processing_time) self.last_process_time = current_time def process_scan_data(self): \"\"\"Batch process data outside of callback\"\"\" if len(self.scan_buffer) == 0: return # Process all buffered data at once while len(self.scan_buffer) > 0: scan_msg = self.scan_buffer.popleft() # Perform actual processing obstacles = self.detect_obstacles(scan_msg) if obstacles: # Publish results if needed pass def detect_obstacles(self, scan_msg): \"\"\"Optimized obstacle detection\"\"\" # Use numpy for efficient array operations # Convert to numpy array for efficient processing ranges = np.array(scan_msg.ranges) # Filter invalid ranges valid_mask = (ranges > scan_msg.range_min) & (ranges < scan_msg.range_max) valid_ranges = ranges[valid_mask]"
 },
 {
  "chapter": "Week 5",
  "week": 5,
  "title": "Advanced ROS 2 Concepts: Launch Files, Parameters, and Lifecycle Nodes",
  "heading": "Efficient Message Handling",
  "url": "/docs/week5/ros2-fundamentals-advanced",
  "text": "array for efficient processing ranges = np.array(scan_msg.ranges) # Filter invalid ranges valid_mask = (ranges > scan_msg.range_min) & (ranges < scan_msg.range_max) valid_ranges = ranges[valid_mask] # Detect obstacles (simplified example) obstacle_threshold = 0.5  # meters obstacles = valid_ranges[valid_ranges < obstacle_threshold] return obstacles def get_average_processing_time(self): \"\"\"Monitor performance\"\"\" if len(self.processing_times) == 0: return 0.0 return sum(self.processing_times) / len(self.processing_times)"
 },
 {
  "chapter": "Week 5",
  "week": 5,
  "title": "Advanced ROS 2 Concepts: Launch Files, Parameters, and Lifecycle Nodes",
  "heading": "Memory Management",
  "url": "/docs/week5/ros2-fundamentals-advanced",
  "text": "from rclpy.node import Node from sensor_msgs.msg import PointCloud2 class MemoryEfficientNode(Node): def __init__(self): super().__init__('memory_efficient_node') # For memory-intensive operations, use generators and iterators self.subscription = self.create_subscription( PointCloud2, 'point_cloud', self.pointcloud_callback, 1  # Minimal queue size ) # Pre-allocate buffers to avoid memory allocation during runtime self.point_buffer = bytearray(1024 * 1024)  # 1MB pre-allocated buffer self.processed_points = [] def pointcloud_callback(self, msg): \"\"\"Memory-efficient point cloud processing\"\"\" # Instead of copying data, work with the original message when possible try: # Process point cloud efficiently points = self.extract_points_memory_efficient(msg) # Process points without creating intermediate large data structures processed = self.filter_points_in_place(points) # Limit output to avoid memory buildup if len(processed) > 1000:  # Limit output size processed = processed[:1000] except Exception as e: self.get_logger().error(f'Error processing point cloud: {e}')"
 },
 {
  "chapter": "Week 5",
  "week": 5,
  "title": "Advanced ROS 2 Concepts: Launch Files, Parameters, and Lifecycle Nodes",
  "heading": "Memory Management",
  "url": "/docs/week5/ros2-fundamentals-advanced",
  "text": "# Limit output to avoid memory buildup if len(processed) > 1000:  # Limit output size processed = processed[:1000] except Exception as e: self.get_logger().error(f'Error processing point cloud: {e}') def extract_points_memory_efficient(self, point_cloud_msg): \"\"\"Extract points with minimal memory allocation\"\"\" # Calculate point size point_step = point_cloud_msg.point_step row_step = point_cloud_msg.row_step # Use memoryview for zero-copy access to data data_view = memoryview(point_cloud_msg.data) points = [] for row_start_idx in range(0, len(data_view), row_step): for col_idx in range(0, point_cloud_msg.width * point_step, point_step): point_offset = row_start_idx + col_idx if point_offset + point_step <= len(data_view): # Extract x, y, z coordinates directly from bytes x = struct.unpack('f', data_view[point_offset:point_offset+4])[0] y = struct.unpack('f', data_view[point_offset+4:point_offset+8])[0] z = struct.unpack('f', data_view[point_offset+8:point_offset+12])[0] points.append((x, y, z)) return points"
 },
 {
  "chapter": "Week 5",
  "week": 5,
  "title": "Advanced ROS 2 Concepts: Launch Files, Parameters, and Lifecycle Nodes",
  "heading": "Memory Management",
  "url": "/docs/week5/ros2-fundamentals-advanced",
  "text": "y = struct.unpack('f', data_view[point_offset+4:point_offset+8])[0] z = struct.unpack('f', data_view[point_offset+8:point_offset+12])[0] points.append((x, y, z)) return points def filter_points_in_place(self, points): \"\"\"Filter points without creating new data structures unnecessarily\"\"\" # Use list comprehension which is more efficient than loops filtered = [(x, y, z) for x, y, z in points if self.is_valid_point(x, y, z)] return filtered def is_valid_point(self, x, y, z): \"\"\"Check if point is valid (not NaN or infinity)\"\"\" return (not (math.isnan(x) or math.isnan(y) or math.isnan(z)) and not (math.isinf(x) or math.isinf(y) or math.isinf(z)))"
 },
 {
  "chapter": "Week 5",
  "week": 5,
  "title": "Advanced ROS 2 Concepts: Launch Files, Parameters, and Lifecycle Nodes",
  "heading": "Advanced Logging",
  "url": "/docs/week5/ros2-fundamentals-advanced",
  "text": "from rclpy.node import Node from rclpy.logging import LoggingSeverity class DebuggableNode(Node): def __init__(self): super().__init__('debuggable_node') # Set up different logging levels for different components self.get_logger().set_level(LoggingSeverity.DEBUG) # Use structured logging with context self.robot_id = 'robot_001' self.component = 'navigation' # Performance monitoring self.performance_log = [] # Start diagnostic timer self.diagnostic_timer = self.create_timer(10.0, self.log_diagnostics) def log_with_context(self, level, message, **kwargs): \"\"\"Log with additional context information\"\"\" context_str = f\"[{self.robot_id}:{self.component}]\" if kwargs: context_str += f\" {kwargs}\" if level == 'DEBUG': self.get_logger().debug(f\"{context_str} {message}\") elif level == 'INFO': self.get_logger().info(f\"{context_str} {message}\") elif level == 'WARN': self.get_logger().warn(f\"{context_str} {message}\") elif level == 'ERROR': self.get_logger().error(f\"{context_str} {message}\") elif level == 'FATAL': self.get_logger().fatal(f\"{context_str} {message}\")"
 },
 {
  "chapter": "Week 5",
  "week": 5,
  "title": "Advanced ROS 2 Concepts: Launch Files, Parameters, and Lifecycle Nodes",
  "heading": "Advanced Logging",
  "url": "/docs/week5/ros2-fundamentals-advanced",
  "text": "{message}\") elif level == 'ERROR': self.get_logger().error(f\"{context_str} {message}\") elif level == 'FATAL': self.get_logger().fatal(f\"{context_str} {message}\") def safe_execute(self, func, *args, **kwargs): \"\"\"Safely execute a function with error handling\"\"\" try: start_time = self.get_clock().now().nanoseconds result = func(*args, **kwargs) end_time = self.get_clock().now().nanoseconds execution_time = (end_time - start_time) / 1e9  # Convert to seconds # Log performance self.performance_log.append({ 'function': func.__name__, 'execution_time': execution_time, 'timestamp': self.get_clock().now().nanoseconds }) return result except Exception as e: # Log the full traceback error_msg = f\"Error in {func.__name__}: {str(e)}\" error_traceback = traceback.format_exc() self.get_logger().error(error_msg) self.get_logger().error(f\"Traceback: {error_traceback}\") # Optionally, send error to diagnostic topic self.report_error(func.__name__, str(e), error_traceback) return None"
 },
 {
  "chapter": "Week 5",
  "week": 5,
  "title": "Advanced ROS 2 Concepts: Launch Files, Parameters, and Lifecycle Nodes",
  "heading": "Advanced Logging",
  "url": "/docs/week5/ros2-fundamentals-advanced",
  "text": "self.get_logger().error(f\"Traceback: {error_traceback}\") # Optionally, send error to diagnostic topic self.report_error(func.__name__, str(e), error_traceback) return None def report_error(self, function_name, error_message, traceback_str): \"\"\"Report error to diagnostic system\"\"\" # In a real system, this might publish to a diagnostic topic self.get_logger().error(f\"Diagnostics - Function: {function_name}\") self.get_logger().error(f\"Error: {error_message}\") def log_diagnostics(self): \"\"\"Log periodic diagnostics\"\"\" if self.performance_log: avg_time = sum(entry['execution_time'] for entry in self.performance_log) / len(self.performance_log) self.get_logger().info(f\"Average execution time: {avg_time:.4f}s over {len(self.performance_log)} calls\") # Clear old performance data to avoid memory buildup if len(self.performance_log) > 1000: self.performance_log = self.performance_log[-500:]  # Keep last 500 entries def main(): rclpy.init() node = DebuggableNode()"
 },
 {
  "chapter": "Week 5",
  "week": 5,
  "title": "Advanced ROS 2 Concepts: Launch Files, Parameters, and Lifecycle Nodes",
  "heading": "Advanced Logging",
  "url": "/docs/week5/ros2-fundamentals-advanced",
  "text": "data to avoid memory buildup if len(self.performance_log) > 1000: self.performance_log = self.performance_log[-500:]  # Keep last 500 entries def main(): rclpy.init() node = DebuggableNode() try: rclpy.spin(node) except KeyboardInterrupt: node.get_logger().info('Node interrupted by user') except Exception as e: node.get_logger().fatal(f'Fatal error: {e}') exc_type, exc_value, exc_traceback = sys.exc_info() node.get_logger().fatal(f'Exception traceback: {traceback.format_exception(exc_type, exc_value, exc_traceback)}') finally: node.destroy_node() rclpy.shutdown() if __name__ == '__main__': main()"
 },
 {
  "chapter": "Week 5",
  "week": 5,
  "title": "Advanced ROS 2 Concepts: Launch Files, Parameters, and Lifecycle Nodes",
  "heading": "Weekly Hands-On Exercise",
  "url": "/docs/week5/ros2-fundamentals-advanced",
  "text": "Create an advanced ROS 2 system with the following components: 1. Implement a launch file that starts multiple nodes with different configurations 2. Create a parameter system that allows runtime configuration of robot behavior 3. Design a lifecycle node for managing a complex subsystem 4. Optimize one of your nodes for performance and memory efficiency 5. Add comprehensive logging and debugging capabilities to your system"
 },
 {
  "chapter": "Week 5",
  "week": 5,
  "title": "Advanced ROS 2 Concepts: Launch Files, Parameters, and Lifecycle Nodes",
  "heading": "Review Questions",
  "url": "/docs/week5/ros2-fundamentals-advanced",
  "text": "1. What are the advantages of using lifecycle nodes over regular nodes? 2. How do launch files improve system management in ROS 2? 3. What are the best practices for parameter management in ROS 2? 4. How can you optimize ROS 2 systems for performance?"
 },
 {
  "chapter": "Week 5",
  "week": 5,
  "title": "Advanced ROS 2 Concepts: Launch Files, Parameters, and Lifecycle Nodes",
  "heading": "Check Your Understanding",
  "url": "/docs/week5/ros2-fundamentals-advanced",
  "text": "<Quiz quizId=\"ros2-advanced\" questions={ROS2_ADVANCED_QUIZZES['ros2-advanced'].questions} />"
 },
 {
  "chapter": "Week 5",
  "week": 5,
  "title": "Advanced ROS 2 Concepts: Launch Files, Parameters, and Lifecycle Nodes",
  "heading": "Further Reading",
  "url": "/docs/week5/ros2-fundamentals-advanced",
  "text": "- [ROS 2 Launch Documentation](https://docs.ros.org/en/humble/Tutorials/Intermediate/Launch/Launch-Main.html) - [ROS 2 Parameters Guide](https://docs.ros.org/en/humble/Tutorials/Beginner-CLI-Tools/Understanding-ROS2-Parameters/Understanding-ROS2-Parameters.html) - [Lifecycle Nodes Tutorial](https://docs.ros.org/en/humble/Tutorials/Advanced/Lifecycle-Nodes.html) - \"Effective Robotics Programming with ROS\" by Anil Mahtani"
 },
 {
  "chapter": "Week 6",
  "week": 6,
  "title": "Robot Simulation with Gazebo",
  "heading": "",
  "url": "/docs/week6/gazebo-simulation",
  "text": "This chapter covers Gazebo simulation environment setup, robot modeling, physics simulation, and integration with ROS 2 for testing robotic systems in realistic virtual environments."
 },
 {
  "chapter": "Week 6",
  "week": 6,
  "title": "Robot Simulation with Gazebo",
  "heading": "Learning Objectives",
  "url": "/docs/week6/gazebo-simulation",
  "text": "By the end of this week, you will be able to: - Set up and configure Gazebo simulation environment - Create robot models and environments for simulation - Implement sensor simulation and physics properties - Integrate Gazebo with ROS 2 for realistic testing - Design custom worlds and simulation scenarios"
 },
 {
  "chapter": "Week 6",
  "week": 6,
  "title": "Robot Simulation with Gazebo",
  "heading": "Introduction to Gazebo",
  "url": "/docs/week6/gazebo-simulation",
  "text": "Gazebo is a 3D dynamic simulator that provides accurate physics simulation and rendering. It's widely used in robotics for testing algorithms, robot designs, and control systems before deploying on real hardware."
 },
 {
  "chapter": "Week 6",
  "week": 6,
  "title": "Robot Simulation with Gazebo",
  "heading": "Key Features of Gazebo",
  "url": "/docs/week6/gazebo-simulation",
  "text": "- **Accurate physics simulation** using ODE, Bullet, Simbody, or DART - **High-quality rendering** with OGRE - **Multiple sensors** (camera, lidar, IMU, etc.) - **Plugins system** for custom functionality - **Integration with ROS/ROS 2**"
 },
 {
  "chapter": "Week 6",
  "week": 6,
  "title": "Robot Simulation with Gazebo",
  "heading": "Installation and Setup",
  "url": "/docs/week6/gazebo-simulation",
  "text": "sudo apt install gazebo libgazebo-dev sudo apt install ros-humble-gazebo-ros ros-humble-gazebo-ros-pkgs ros-humble-gazebo-plugins gz sim --version"
 },
 {
  "chapter": "Week 6",
  "week": 6,
  "title": "Robot Simulation with Gazebo",
  "heading": "URDF for Gazebo Integration",
  "url": "/docs/week6/gazebo-simulation",
  "text": "<?xml version=\"1.0\"?> <robot name=\"simple_robot\" xmlns:xacro=\"http://www.ros.org/wiki/xacro\"> <!-- Base Link --> <link name=\"base_link\"> <visual> <geometry> <box size=\"0.5 0.5 0.2\"/> </geometry> <material name=\"blue\"> <color rgba=\"0 0 1 1\"/> </material> </visual> <collision> <geometry> <box size=\"0.5 0.5 0.2\"/> </geometry> </collision> <inertial> <mass value=\"1.0\"/> <inertia ixx=\"0.1\" ixy=\"0\" ixz=\"0\" iyy=\"0.1\" iyz=\"0\" izz=\"0.1\"/> </inertial> </link> <!-- Gazebo-specific properties --> <gazebo reference=\"base_link\"> <material>Gazebo/Blue</material> <mu1>0.2</mu1> <mu2>0.2</mu2> </gazebo> </robot>"
 },
 {
  "chapter": "Week 6",
  "week": 6,
  "title": "Robot Simulation with Gazebo",
  "heading": "Adding Differential Drive Controller",
  "url": "/docs/week6/gazebo-simulation",
  "text": "<!-- Differential Drive Plugin --> <gazebo> <plugin name=\"diff_drive\" filename=\"libgazebo_ros_diff_drive.so\"> <left_joint>left_wheel_joint</left_joint> <right_joint>right_wheel_joint</right_joint> <wheel_separation>0.3</wheel_separation> <wheel_diameter>0.1</wheel_diameter> <command_topic>cmd_vel</command_topic> <odometry_topic>odom</odometry_topic> <odometry_frame>odom</odometry_frame> <robot_base_frame>base_link</robot_base_frame> </plugin> </gazebo>"
 },
 {
  "chapter": "Week 6",
  "week": 6,
  "title": "Robot Simulation with Gazebo",
  "heading": "Complete Robot Model with Sensors",
  "url": "/docs/week6/gazebo-simulation",
  "text": "<?xml version=\"1.0\"?> <robot name=\"mobile_robot\" xmlns:xacro=\"http://www.ros.org/wiki/xacro\"> <!-- Base link --> <link name=\"base_link\"> <visual> <geometry> <cylinder radius=\"0.2\" length=\"0.1\"/> </geometry> <material name=\"gray\"> <color rgba=\"0.5 0.5 0.5 1\"/> </material> </visual> <collision> <geometry> <cylinder radius=\"0.2\" length=\"0.1\"/> </geometry> </collision> <inertial> <mass value=\"10.0\"/> <inertia ixx=\"0.4\" ixy=\"0\" ixz=\"0\" iyy=\"0.4\" iyz=\"0\" izz=\"0.2\"/> </inertial> </link> <!-- Wheels --> <link name=\"left_wheel\"> <visual> <geometry> <cylinder radius=\"0.1\" length=\"0.05\"/> </geometry> <material name=\"black\"> <color rgba=\"0 0 0 1\"/> </material> </visual> <collision> <geometry> <cylinder radius=\"0.1\" length=\"0.05\"/> </geometry> </collision> <inertial> <mass value=\"1.0\"/> <inertia ixx=\"0.01\" ixy=\"0\" ixz=\"0\" iyy=\"0.01\" iyz=\"0\" izz=\"0.005\"/> </inertial> </link>"
 },
 {
  "chapter": "Week 6",
  "week": 6,
  "title": "Robot Simulation with Gazebo",
  "heading": "Complete Robot Model with Sensors",
  "url": "/docs/week6/gazebo-simulation",
  "text": "<geometry> <cylinder radius=\"0.1\" length=\"0.05\"/> </geometry> </collision> <inertial> <mass value=\"1.0\"/> <inertia ixx=\"0.01\" ixy=\"0\" ixz=\"0\" iyy=\"0.01\" iyz=\"0\" izz=\"0.005\"/> </inertial> </link> <link name=\"right_wheel\"> <visual> <geometry> <cylinder radius=\"0.1\" length=\"0.05\"/> </geometry> <material name=\"black\"> <color rgba=\"0 0 0 1\"/> </material> </visual> <collision> <geometry> <cylinder radius=\"0.1\" length=\"0.05\"/> </geometry> </collision> <inertial> <mass value=\"1.0\"/> <inertia ixx=\"0.01\" ixy=\"0\" ixz=\"0\" iyy=\"0.01\" iyz=\"0\" izz=\"0.005\"/> </inertial> </link> <!-- Joints --> <joint name=\"left_wheel_joint\" type=\"continuous\"> <parent link=\"base_link\"/> <child link=\"left_wheel\"/> <origin xyz=\"0 0.2 -0.05\" rpy=\"1.5707 0 0\"/> <axis xyz=\"0 0 1\"/> </joint> <joint name=\"right_wheel_joint\" type=\"continuous\"> <parent link=\"base_link\"/> <child link=\"right_wheel\"/> <origin xyz=\"0 -0.2 -0.05\" rpy=\"1.5707 0 0\"/> <axis xyz=\"0 0 1\"/> </joint>"
 },
 {
  "chapter": "Week 6",
  "week": 6,
  "title": "Robot Simulation with Gazebo",
  "heading": "Complete Robot Model with Sensors",
  "url": "/docs/week6/gazebo-simulation",
  "text": "0 1\"/> </joint> <joint name=\"right_wheel_joint\" type=\"continuous\"> <parent link=\"base_link\"/> <child link=\"right_wheel\"/> <origin xyz=\"0 -0.2 -0.05\" rpy=\"1.5707 0 0\"/> <axis xyz=\"0 0 1\"/> </joint> <!-- Camera sensor --> <link name=\"camera_link\"> <visual> <geometry> <box size=\"0.05 0.05 0.05\"/> </geometry> </visual> <collision> <geometry> <box size=\"0.05 0.05 0.05\"/> </geometry> </collision> <inertial> <mass value=\"0.1\"/> <inertia ixx=\"0.001\" ixy=\"0\" ixz=\"0\" iyy=\"0.001\" iyz=\"0\" izz=\"0.001\"/> </inertial> </link> <joint name=\"camera_joint\" type=\"fixed\"> <parent link=\"base_link\"/> <child link=\"camera_link\"/> <origin xyz=\"0.15 0 0.1\" rpy=\"0 0 0\"/> </joint> <!-- Gazebo plugins and materials --> <gazebo reference=\"base_link\"> <material>Gazebo/Gray</material> <mu1>0.8</mu1> <mu2>0.8</mu2> </gazebo> <gazebo reference=\"left_wheel\"> <material>Gazebo/Black</material> <mu1>0.9</mu1> <mu2>0.9</mu2> </gazebo> <gazebo reference=\"right_wheel\"> <material>Gazebo/Black</material> <mu1>0.9</mu1> <mu2>0.9</mu2> </gazebo> <gazebo reference=\"camera_link\"> <material>Gazebo/Red</material> </gazebo>"
 },
 {
  "chapter": "Week 6",
  "week": 6,
  "title": "Robot Simulation with Gazebo",
  "heading": "Complete Robot Model with Sensors",
  "url": "/docs/week6/gazebo-simulation",
  "text": "</gazebo> <gazebo reference=\"right_wheel\"> <material>Gazebo/Black</material> <mu1>0.9</mu1> <mu2>0.9</mu2> </gazebo> <gazebo reference=\"camera_link\"> <material>Gazebo/Red</material> </gazebo> <!-- Differential drive plugin --> <gazebo> <plugin name=\"diff_drive\" filename=\"libgazebo_ros_diff_drive.so\"> <left_joint>left_wheel_joint</left_joint> <right_joint>right_wheel_joint</right_joint> <wheel_separation>0.4</wheel_separation> <wheel_diameter>0.2</wheel_diameter> <command_topic>cmd_vel</command_topic> <odometry_topic>odom</odometry_topic> <odometry_frame>odom</odometry_frame> <robot_base_frame>base_link</robot_base_frame> <publish_odom>true</publish_odom> <publish_odom_tf>true</publish_odom_tf> <publish_wheel_tf>true</publish_wheel_tf> </plugin> </gazebo>"
 },
 {
  "chapter": "Week 6",
  "week": 6,
  "title": "Robot Simulation with Gazebo",
  "heading": "Complete Robot Model with Sensors",
  "url": "/docs/week6/gazebo-simulation",
  "text": "<robot_base_frame>base_link</robot_base_frame> <publish_odom>true</publish_odom> <publish_odom_tf>true</publish_odom_tf> <publish_wheel_tf>true</publish_wheel_tf> </plugin> </gazebo> <!-- Camera sensor plugin --> <gazebo reference=\"camera_link\"> <sensor name=\"camera\" type=\"camera\"> <update_rate>30</update_rate> <camera name=\"head\"> <horizontal_fov>1.3962634</horizontal_fov> <image> <width>640</width> <height>480</height> <format>R8G8B8</format> </image> <clip> <near>0.1</near> <far>100</far> </clip> </camera> <plugin name=\"camera_controller\" filename=\"libgazebo_ros_camera.so\"> <frame_name>camera_link</frame_name> <topic_name>camera/image_raw</topic_name> </plugin> </sensor> </gazebo> <!-- LiDAR sensor plugin --> <gazebo reference=\"base_link\"> <sensor name=\"lidar\" type=\"ray\"> <ray> <scan> <horizontal> <samples>360</samples> <resolution>1</resolution> <min_angle>-3.14159</min_angle> <max_angle>3.14159</max_angle> </horizontal> </scan> <range> <min>0.1</min> <max>30.0</max> <resolution>0.01</resolution> </range> </ray> <plugin name=\"lidar_controller\" filename=\"libgazebo_ros_ray.so\"> <frame_name>base_link</frame_name> <topic_name>scan</topic_name> </plugin> </sensor> </gazebo> </robot>"
 },
 {
  "chapter": "Week 6",
  "week": 6,
  "title": "Robot Simulation with Gazebo",
  "heading": "Launch File Example",
  "url": "/docs/week6/gazebo-simulation",
  "text": "from launch import LaunchDescription from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument from launch.launch_description_sources import PythonLaunchDescriptionSource from launch.substitutions import PathJoinSubstitution, LaunchConfiguration from launch_ros.actions import Node from launch_ros.substitutions import FindPackageShare def generate_launch_description(): # Declare launch arguments world_arg = DeclareLaunchArgument( 'world', default_value='empty.sdf', description='Choose one of the world files from `/gazebo_ros/worlds`' ) # Launch Gazebo gazebo = IncludeLaunchDescription( PythonLaunchDescriptionSource([ PathJoinSubstitution([ FindPackageShare('gazebo_ros'), 'launch', 'gazebo.launch.py' ]) ]), launch_arguments={ 'world': LaunchConfiguration('world'), 'verbose': 'false', }.items() ) # Spawn robot in Gazebo spawn_entity = Node( package='gazebo_ros', executable='spawn_entity.py', arguments=[ '-topic', 'robot_description', '-entity', 'mobile_robot', '-x', '0', '-y', '0', '-z', '0.1' ], output='screen' )"
 },
 {
  "chapter": "Week 6",
  "week": 6,
  "title": "Robot Simulation with Gazebo",
  "heading": "Launch File Example",
  "url": "/docs/week6/gazebo-simulation",
  "text": "spawn_entity = Node( package='gazebo_ros', executable='spawn_entity.py', arguments=[ '-topic', 'robot_description', '-entity', 'mobile_robot', '-x', '0', '-y', '0', '-z', '0.1' ], output='screen' ) # Robot state publisher robot_state_publisher = Node( package='robot_state_publisher', executable='robot_state_publisher', name='robot_state_publisher', parameters=[{ 'use_sim_time': True, 'robot_description': open('/path/to/robot.urdf').read() }] ) return LaunchDescription([ world_arg, gazebo, robot_state_publisher, spawn_entity, ])"
 },
 {
  "chapter": "Week 6",
  "week": 6,
  "title": "Robot Simulation with Gazebo",
  "heading": "Camera Sensor Configuration",
  "url": "/docs/week6/gazebo-simulation",
  "text": "<gazebo reference=\"camera_link\"> <sensor name=\"camera\" type=\"camera\"> <update_rate>30</update_rate> <camera name=\"head\"> <horizontal_fov>1.3962634</horizontal_fov>  <!-- 80 degrees --> <image> <width>640</width> <height>480</height> <format>R8G8B8</format> </image> <clip> <near>0.1</near> <far>100</far> </clip> <noise> <type>gaussian</type> <mean>0.0</mean> <stddev>0.007</stddev> </noise> </camera> <plugin name=\"camera_controller\" filename=\"libgazebo_ros_camera.so\"> <frame_name>camera_link</frame_name> <topic_name>camera/image_raw</topic_name> <camera_info_topic_name>camera/camera_info</camera_info_topic_name> </plugin> </sensor> </gazebo>"
 },
 {
  "chapter": "Week 6",
  "week": 6,
  "title": "Robot Simulation with Gazebo",
  "heading": "LiDAR Sensor Configuration",
  "url": "/docs/week6/gazebo-simulation",
  "text": "<gazebo reference=\"lidar_link\"> <sensor name=\"lidar\" type=\"ray\"> <ray> <scan> <horizontal> <samples>720</samples> <resolution>1</resolution> <min_angle>-3.14159</min_angle> <max_angle>3.14159</max_angle> </horizontal> <vertical> <samples>1</samples> <resolution>1</resolution> <min_angle>0</min_angle> <max_angle>0</max_angle> </vertical> </scan> <range> <min>0.1</min> <max>10.0</max> <resolution>0.01</resolution> </range> </ray> <plugin name=\"lidar_controller\" filename=\"libgazebo_ros_ray.so\"> <frame_name>lidar_link</frame_name> <topic_name>scan</topic_name> <gaussian_noise>0.01</gaussian_noise> </plugin> </sensor> </gazebo>"
 },
 {
  "chapter": "Week 6",
  "week": 6,
  "title": "Robot Simulation with Gazebo",
  "heading": "IMU Sensor Configuration",
  "url": "/docs/week6/gazebo-simulation",
  "text": "<gazebo reference=\"imu_link\"> <sensor name=\"imu_sensor\" type=\"imu\"> <always_on>true</always_on> <update_rate>100</update_rate> <visualize>true</visualize> <topic>__default_topic__</topic> <imu> <angular_velocity> <x> <noise type=\"gaussian\"> <mean>0.0</mean> <stddev>2e-4</stddev> <bias_mean>0.0000075</bias_mean> <bias_stddev>0.0000008</bias_stddev> </noise> </x> <y> <noise type=\"gaussian\"> <mean>0.0</mean> <stddev>2e-4</stddev> <bias_mean>0.0000075</bias_mean> <bias_stddev>0.0000008</bias_stddev> </noise> </y> <z> <noise type=\"gaussian\"> <mean>0.0</mean> <stddev>2e-4</stddev> <bias_mean>0.0000075</bias_mean> <bias_stddev>0.0000008</bias_stddev> </noise> </z> </angular_velocity> <linear_acceleration> <x> <noise type=\"gaussian\"> <mean>0.0</mean> <stddev>1.7e-2</stddev> <bias_mean>0.1</bias_mean> <bias_stddev>0.001</bias_stddev> </noise> </x> <y> <noise type=\"gaussian\"> <mean>0.0</mean> <stddev>1.7e-2</stddev> <bias_mean>0.1</bias_mean> <bias_stddev>0.001</bias_stddev> </noise> </y> <z> <noise type=\"gaussian\"> <mean>0.0</mean> <stddev>1.7e-2</stddev> <bias_mean>0.1</bias_mean> <bias_stddev>0.001</bias_stddev> </noise> </z> </linear_acceleration> </imu> <plugin name=\"imu_plugin\" filename=\"libgazebo_ros_imu.so\"> <frame_name>imu_link</frame_name> <topic_name>imu/data</topic_name> <serviceName>imu/service</serviceName> </plugin> </sensor> </gazebo>"
 },
 {
  "chapter": "Week 6",
  "week": 6,
  "title": "Robot Simulation with Gazebo",
  "heading": "Creating a Custom World",
  "url": "/docs/week6/gazebo-simulation",
  "text": "<?xml version=\"1.0\" ?> <sdf version=\"1.6\"> <world name=\"simple_world\"> <!-- Include models --> <include> <uri>model://ground_plane</uri> </include> <include> <uri>model://sun</uri> </include> <!-- Define custom objects --> <model name=\"simple_obstacle\"> <pose>2 2 0.5 0 0 0</pose> <link name=\"link\"> <collision name=\"collision\"> <geometry> <box> <size>1 1 1</size> </box> </geometry> </collision> <visual name=\"visual\"> <geometry> <box> <size>1 1 1</size> </box> </geometry> <material> <ambient>1 0 0 1</ambient> <diffuse>1 0 0 1</diffuse> </material> </visual> </link> </model> <!-- Table with objects --> <model name=\"table\"> <pose>0 0 0 0 0 0</pose> <link name=\"table_surface\"> <collision name=\"collision\"> <geometry> <box> <size>1.5 1 0.05</size> </box> </geometry> </collision> <visual name=\"visual\"> <geometry> <box> <size>1.5 1 0.05</size> </box> </geometry> <material> <ambient>0.8 0.6 0.4 1</ambient> <diffuse>0.8 0.6 0.4 1</diffuse> </material> </visual> <inertial> <mass>10</mass> <inertia> <ixx>1.0</ixx> <ixy>0</ixy> <ixz>0</ixz> <iyy>1.0</iyy> <iyz>0</iyz> <izz>1.0</izz> </inertia> </inertial> </link> </model>"
 },
 {
  "chapter": "Week 6",
  "week": 6,
  "title": "Robot Simulation with Gazebo",
  "heading": "Creating a Custom World",
  "url": "/docs/week6/gazebo-simulation",
  "text": "0.4 1</diffuse> </material> </visual> <inertial> <mass>10</mass> <inertia> <ixx>1.0</ixx> <ixy>0</ixy> <ixz>0</ixz> <iyy>1.0</iyy> <iyz>0</iyz> <izz>1.0</izz> </inertia> </inertial> </link> </model> <!-- Physics engine configuration --> <physics name=\"1ms\" type=\"ode\"> <max_step_size>0.001</max_step_size> <real_time_factor>1</real_time_factor> <real_time_update_rate>1000</real_time_update_rate> <ode> <solver> <type>quick</type> <iters>10</iters> <sor>1.3</sor> </solver> <constraints> <cfm>0</cfm> <erp>0.2</erp> <contact_max_correcting_vel>100</contact_max_correcting_vel> <contact_surface_layer>0.001</contact_surface_layer> </constraints> </ode> </physics> </world> </sdf>"
 },
 {
  "chapter": "Week 6",
  "week": 6,
  "title": "Robot Simulation with Gazebo",
  "heading": "Custom Gazebo Plugins",
  "url": "/docs/week6/gazebo-simulation",
  "text": "#include <gazebo/common/Plugin.hh> #include <gazebo/physics/physics.hh> #include <gazebo/transport/transport.hh> #include <rclcpp/rclcpp.hpp> #include <geometry_msgs/msg/twist.hpp> namespace gazebo { class CustomController : public ModelPlugin { public: void Load(physics::ModelPtr _model, sdf::ElementPtr _sdf) { this->model = _model; this->world = _model->GetWorld(); // Get joints this->leftJoint = _model->GetJoint(\"left_wheel_joint\"); this->rightJoint = _model->GetJoint(\"right_wheel_joint\"); // Initialize ROS if (!rclcpp::ok()) { rclcpp::init(argc, argv); } this->node = std::make_shared<rclcpp::Node>(\"gazebo_custom_controller\"); // Create ROS subscriber this->cmdVelSub = this->node->create_subscription<geometry_msgs::msg::Twist>( \"cmd_vel\", 10, std::bind(&CustomController::cmdVelCallback, this, std::placeholders::_1)); // Connect to Gazebo update event this->updateConnection = event::Events::ConnectWorldUpdateBegin( std::bind(&CustomController::OnUpdate, this)); } private: void cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg) { this->targetLinearVel = msg->linear.x; this->targetAngularVel = msg->angular.z; }"
 },
 {
  "chapter": "Week 6",
  "week": 6,
  "title": "Robot Simulation with Gazebo",
  "heading": "Custom Gazebo Plugins",
  "url": "/docs/week6/gazebo-simulation",
  "text": "this)); } private: void cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg) { this->targetLinearVel = msg->linear.x; this->targetAngularVel = msg->angular.z; } void OnUpdate() { // Calculate wheel velocities based on target linear and angular velocities double wheelSep = 0.4; // Wheel separation double wheelRadius = 0.1; // Wheel radius double leftVel = (this->targetLinearVel - this->targetAngularVel * wheelSep / 2.0) / wheelRadius; double rightVel = (this->targetLinearVel + this->targetAngularVel * wheelSep / 2.0) / wheelRadius; // Apply velocities to joints this->leftJoint->SetParam(\"vel\", 0, leftVel); this->rightJoint->SetParam(\"vel\", 0, rightVel); } physics::ModelPtr model; physics::WorldPtr world; physics::JointPtr leftJoint; physics::JointPtr rightJoint; event::ConnectionPtr updateConnection; rclcpp::Node::SharedPtr node; rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmdVelSub; double targetLinearVel = 0.0; double targetAngularVel = 0.0; }; // Register plugin GZ_REGISTER_MODEL_PLUGIN(CustomController) }"
 },
 {
  "chapter": "Week 6",
  "week": 6,
  "title": "Robot Simulation with Gazebo",
  "heading": "Gazebo ROS Bridge",
  "url": "/docs/week6/gazebo-simulation",
  "text": "from rclpy.node import Node from geometry_msgs.msg import Twist from sensor_msgs.msg import LaserScan, Image from nav_msgs.msg import Odometry from tf2_geometry_msgs import PointStamped class GazeboROSBridge(Node): def __init__(self): super().__init__('gazebo_ros_bridge') # Publishers for sensor data self.scan_pub = self.create_publisher(LaserScan, '/scan', 10) self.image_pub = self.create_publisher(Image, '/camera/image_raw', 10) self.odom_pub = self.create_publisher(Odometry, '/odom', 10) # Subscribers for control commands self.cmd_vel_sub = self.create_subscription( Twist, '/cmd_vel', self.cmd_vel_callback, 10 ) # TF broadcaster self.tf_broadcaster = tf2_ros.TransformBroadcaster(self) # Timer for publishing data self.timer = self.create_timer(0.05, self.publish_sensor_data)  # 20 Hz # Robot state self.linear_vel = 0.0 self.angular_vel = 0.0 self.x = 0.0 self.y = 0.0 self.theta = 0.0 def cmd_vel_callback(self, msg): \"\"\"Handle velocity commands from ROS\"\"\" self.linear_vel = msg.linear.x self.angular_vel = msg.angular.z # In a real system, this would send the command to Gazebo self.get_logger().info(f'Received cmd_vel: linear={self.linear_vel}, angular={self.angular_vel}')"
 },
 {
  "chapter": "Week 6",
  "week": 6,
  "title": "Robot Simulation with Gazebo",
  "heading": "Gazebo ROS Bridge",
  "url": "/docs/week6/gazebo-simulation",
  "text": "self.angular_vel = msg.angular.z # In a real system, this would send the command to Gazebo self.get_logger().info(f'Received cmd_vel: linear={self.linear_vel}, angular={self.angular_vel}') def publish_sensor_data(self): \"\"\"Publish simulated sensor data\"\"\" # Simulate odometry self.simulate_odometry() # Simulate LiDAR scan self.simulate_lidar_scan() # Simulate camera image self.simulate_camera_image() def simulate_odometry(self): \"\"\"Simulate odometry data\"\"\" # Update robot position based on velocities dt = 0.05  # 20 Hz self.x += self.linear_vel * dt * cos(self.theta) self.y += self.linear_vel * dt * sin(self.theta) self.theta += self.angular_vel * dt # Create odometry message odom_msg = Odometry() odom_msg.header.stamp = self.get_clock().now().to_msg() odom_msg.header.frame_id = 'odom' odom_msg.child_frame_id = 'base_link' # Position odom_msg.pose.pose.position.x = self.x odom_msg.pose.pose.position.y = self.y odom_msg.pose.pose.position.z = 0.0"
 },
 {
  "chapter": "Week 6",
  "week": 6,
  "title": "Robot Simulation with Gazebo",
  "heading": "Gazebo ROS Bridge",
  "url": "/docs/week6/gazebo-simulation",
  "text": "odom_msg.header.frame_id = 'odom' odom_msg.child_frame_id = 'base_link' # Position odom_msg.pose.pose.position.x = self.x odom_msg.pose.pose.position.y = self.y odom_msg.pose.pose.position.z = 0.0 # Orientation (convert theta to quaternion) from tf_transformations import quaternion_from_euler quat = quaternion_from_euler(0, 0, self.theta) odom_msg.pose.pose.orientation.x = quat[0] odom_msg.pose.pose.orientation.y = quat[1] odom_msg.pose.pose.orientation.z = quat[2] odom_msg.pose.pose.orientation.w = quat[3] # Velocity odom_msg.twist.twist.linear.x = self.linear_vel odom_msg.twist.twist.angular.z = self.angular_vel self.odom_pub.publish(odom_msg) # Broadcast TF t = TransformStamped() t.header.stamp = self.get_clock().now().to_msg() t.header.frame_id = 'odom' t.child_frame_id = 'base_link' t.transform.translation.x = self.x t.transform.translation.y = self.y t.transform.translation.z = 0.0 t.transform.rotation.x = quat[0] t.transform.rotation.y = quat[1] t.transform.rotation.z = quat[2] t.transform.rotation.w = quat[3] self.tf_broadcaster.sendTransform(t)"
 },
 {
  "chapter": "Week 6",
  "week": 6,
  "title": "Robot Simulation with Gazebo",
  "heading": "Gazebo ROS Bridge",
  "url": "/docs/week6/gazebo-simulation",
  "text": "= 0.0 t.transform.rotation.x = quat[0] t.transform.rotation.y = quat[1] t.transform.rotation.z = quat[2] t.transform.rotation.w = quat[3] self.tf_broadcaster.sendTransform(t) def simulate_lidar_scan(self): \"\"\"Simulate LiDAR scan data\"\"\" scan_msg = LaserScan() scan_msg.header.stamp = self.get_clock().now().to_msg() scan_msg.header.frame_id = 'laser_frame' scan_msg.angle_min = -3.14159 scan_msg.angle_max = 3.14159 scan_msg.angle_increment = 0.0174533  # 1 degree scan_msg.time_increment = 0.0 scan_msg.scan_time = 0.1 scan_msg.range_min = 0.1 scan_msg.range_max = 30.0 # Simulate ranges with some obstacles num_ranges = int((scan_msg.angle_max - scan_msg.angle_min) / scan_msg.angle_increment) + 1 ranges = [30.0] * num_ranges  # Default to max range # Add some obstacles at specific angles obstacle_angles = [0, 45, 90, 135, 180, 225, 270, 315]  # In degrees for angle_deg in obstacle_angles: angle_rad = math.radians(angle_deg) idx = int((angle_rad - scan_msg.angle_min) / scan_msg.angle_increment) if 0 <= idx < len(ranges): ranges[idx] = 2.0  # Obstacle at 2m scan_msg.ranges = ranges self.scan_pub.publish(scan_msg)"
 },
 {
  "chapter": "Week 6",
  "week": 6,
  "title": "Robot Simulation with Gazebo",
  "heading": "Gazebo ROS Bridge",
  "url": "/docs/week6/gazebo-simulation",
  "text": "idx = int((angle_rad - scan_msg.angle_min) / scan_msg.angle_increment) if 0 <= idx < len(ranges): ranges[idx] = 2.0  # Obstacle at 2m scan_msg.ranges = ranges self.scan_pub.publish(scan_msg) def simulate_camera_image(self): \"\"\"Simulate camera image data\"\"\" # This would normally come from Gazebo, but we'll create a dummy image image_msg = Image() image_msg.header.stamp = self.get_clock().now().to_msg() image_msg.header.frame_id = 'camera_frame' image_msg.height = 480 image_msg.width = 640 image_msg.encoding = 'rgb8' image_msg.is_bigendian = False image_msg.step = 640 * 3  # Width * bytes per pixel # Create dummy image data (all white) image_data = [255] * (640 * 480 * 3)  # White image image_msg.data = image_data self.image_pub.publish(image_msg) def main(): rclpy.init() bridge = GazeboROSBridge() try: rclpy.spin(bridge) except KeyboardInterrupt: pass finally: bridge.destroy_node() rclpy.shutdown() if __name__ == '__main__': main()"
 },
 {
  "chapter": "Week 6",
  "week": 6,
  "title": "Robot Simulation with Gazebo",
  "heading": "Performance Optimization",
  "url": "/docs/week6/gazebo-simulation",
  "text": "class OptimizedSensorSimulator: def __init__(self): # Use efficient data structures self.scan_buffer = collections.deque(maxlen=5)  # Only keep last 5 scans # Pre-allocate arrays for performance self.range_array = np.empty(360, dtype=np.float32) self.intensity_array = np.empty(360, dtype=np.float32) def simulate_scan(self, robot_pose, obstacles): \"\"\"Efficiently simulate LiDAR scan\"\"\" # Vectorized operations instead of loops angles = np.linspace(-np.pi, np.pi, 360, dtype=np.float32) # Calculate distances to obstacles in vectorized manner robot_x, robot_y, robot_theta = robot_pose # Transform obstacle coordinates to robot frame rel_x = obstacles[:, 0] - robot_x rel_y = obstacles[:, 1] - robot_y # Calculate distances and angles dists = np.sqrt(rel_x**2 + rel_y**2) angles_to_obstacles = np.arctan2(rel_y, rel_x) - robot_theta # Bin obstacles into scan sectors sector_indices = ((angles_to_obstacles + np.pi) / (2*np.pi) * 360).astype(int) sector_indices = np.clip(sector_indices, 0, 359) # Find minimum distance in each sector self.range_array.fill(np.inf) for i, sector in enumerate(sector_indices): if dists[i] < self.range_array[sector]: self.range_array[sector] = dists[i]"
 },
 {
  "chapter": "Week 6",
  "week": 6,
  "title": "Robot Simulation with Gazebo",
  "heading": "Performance Optimization",
  "url": "/docs/week6/gazebo-simulation",
  "text": "0, 359) # Find minimum distance in each sector self.range_array.fill(np.inf) for i, sector in enumerate(sector_indices): if dists[i] < self.range_array[sector]: self.range_array[sector] = dists[i] # Convert inf to max range self.range_array[self.range_array == np.inf] = 30.0 return self.range_array"
 },
 {
  "chapter": "Week 6",
  "week": 6,
  "title": "Robot Simulation with Gazebo",
  "heading": "Debugging Simulation Issues",
  "url": "/docs/week6/gazebo-simulation",
  "text": "from rclpy.node import Node from std_msgs.msg import Float32 from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus class SimulationDiagnostics(Node): def __init__(self): super().__init__('simulation_diagnostics') # Publishers for diagnostics self.diag_pub = self.create_publisher(DiagnosticArray, '/diagnostics', 10) self.sim_time_pub = self.create_publisher(Float32, '/sim_time', 10) # Timer for diagnostic checks self.diag_timer = self.create_timer(1.0, self.check_diagnostics) # Simulation state tracking self.last_sim_time = 0.0 self.simulation_running = True def check_diagnostics(self): \"\"\"Check simulation health and publish diagnostics\"\"\" diag_array = DiagnosticArray() diag_array.header.stamp = self.get_clock().now().to_msg() # Check simulation time progression current_time = self.get_clock().now().nanoseconds / 1e9 time_diff = current_time - self.last_sim_time"
 },
 {
  "chapter": "Week 6",
  "week": 6,
  "title": "Robot Simulation with Gazebo",
  "heading": "Debugging Simulation Issues",
  "url": "/docs/week6/gazebo-simulation",
  "text": "diag_array.header.stamp = self.get_clock().now().to_msg() # Check simulation time progression current_time = self.get_clock().now().nanoseconds / 1e9 time_diff = current_time - self.last_sim_time if time_diff < 0.01:  # Less than 10ms since last check status = DiagnosticStatus() status.name = 'Simulation Clock' status.level = DiagnosticStatus.ERROR status.message = 'Simulation time not progressing' diag_array.status.append(status) self.simulation_running = False else: status = DiagnosticStatus() status.name = 'Simulation Clock' status.level = DiagnosticStatus.OK status.message = f'Simulation running at {1.0/time_diff:.2f} Hz' diag_array.status.append(status) self.simulation_running = True # Check physics engine physics_status = DiagnosticStatus() physics_status.name = 'Physics Engine' physics_status.level = DiagnosticStatus.OK physics_status.message = 'Running normally' diag_array.status.append(physics_status) # Check sensor data sensor_status = DiagnosticStatus() sensor_status.name = 'Sensor Data' sensor_status.level = DiagnosticStatus.WARN sensor_status.message = 'Check sensor topics for data' diag_array.status.append(sensor_status)"
 },
 {
  "chapter": "Week 6",
  "week": 6,
  "title": "Robot Simulation with Gazebo",
  "heading": "Debugging Simulation Issues",
  "url": "/docs/week6/gazebo-simulation",
  "text": "= DiagnosticStatus() sensor_status.name = 'Sensor Data' sensor_status.level = DiagnosticStatus.WARN sensor_status.message = 'Check sensor topics for data' diag_array.status.append(sensor_status) self.diag_pub.publish(diag_array) self.last_sim_time = current_time def main(): rclpy.init() diagnostics = SimulationDiagnostics() try: rclpy.spin(diagnostics) except KeyboardInterrupt: pass finally: diagnostics.destroy_node() rclpy.shutdown() if __name__ == '__main__': main()"
 },
 {
  "chapter": "Week 6",
  "week": 6,
  "title": "Robot Simulation with Gazebo",
  "heading": "Weekly Hands-On Exercise",
  "url": "/docs/week6/gazebo-simulation",
  "text": "Create a complete simulation environment: 1. Design a robot model with differential drive and sensors 2. Create a custom world with obstacles and interesting features 3. Set up ROS 2 integration with the simulation 4. Implement a simple navigation task in the simulated environment 5. Test your robot's performance in different simulated scenarios"
 },
 {
  "chapter": "Week 6",
  "week": 6,
  "title": "Robot Simulation with Gazebo",
  "heading": "Review Questions",
  "url": "/docs/week6/gazebo-simulation",
  "text": "1. What are the main advantages of using Gazebo for robotics simulation? 2. How do you integrate ROS 2 with Gazebo simulation? 3. What are the key components needed for sensor simulation in Gazebo? 4. How can you optimize simulation performance for large environments?"
 },
 {
  "chapter": "Week 6",
  "week": 6,
  "title": "Robot Simulation with Gazebo",
  "heading": "Check Your Understanding",
  "url": "/docs/week6/gazebo-simulation",
  "text": "<Quiz quizId=\"digital-twin-intro\" questions={DIGITAL_TWIN_QUIZZES['digital-twin-intro'].questions} />"
 },
 {
  "chapter": "Week 6",
  "week": 6,
  "title": "Robot Simulation with Gazebo",
  "heading": "Further Reading",
  "url": "/docs/week6/gazebo-simulation",
  "text": "- [Gazebo Documentation](http://gazebosim.org/) - [ROS 2 with Gazebo Tutorial](https://classic.gazebosim.org/tutorials?tut=ros2_overview) - \"Robotics, Vision and Control\" by Peter Corke - \"Programming Robots with ROS\" by Morgan Quigley"
 },
 {
  "chapter": "Week 7",
  "week": 7,
  "title": "NVIDIA Isaac Sim Fundamentals",
  "heading": "",
  "url": "/docs/week7/nvidia-isaac-sim",
  "text": "This chapter introduces NVIDIA Isaac Sim, a comprehensive simulation environment for robotics and AI applications, focusing on GPU-accelerated physics and rendering."
 },
 {
  "chapter": "Week 7",
  "week": 7,
  "title": "NVIDIA Isaac Sim Fundamentals",
  "heading": "Learning Objectives",
  "url": "/docs/week7/nvidia-isaac-sim",
  "text": "By the end of this week, you will be able to: - Install and configure NVIDIA Isaac Sim - Create and configure robot assets for simulation - Implement sensor simulation with realistic physics - Integrate Isaac Sim with ROS 2 and other frameworks"
 },
 {
  "chapter": "Week 7",
  "week": 7,
  "title": "NVIDIA Isaac Sim Fundamentals",
  "heading": "Prerequisites",
  "url": "/docs/week7/nvidia-isaac-sim",
  "text": "- Understanding of simulation environments and robot models (Week 6) - Basic knowledge of NVIDIA GPU computing - Understanding of ROS 2 concepts (Weeks 1-4)"
 },
 {
  "chapter": "Week 7",
  "week": 7,
  "title": "NVIDIA Isaac Sim Fundamentals",
  "heading": "Introduction to NVIDIA Isaac Sim",
  "url": "/docs/week7/nvidia-isaac-sim",
  "text": "NVIDIA Isaac Sim is an end-to-end simulation application and synthetic data generation tool for robotics. It's built on NVIDIA Omniverse and provides: - GPU-accelerated physics simulation using PhysX - High-fidelity rendering with RTX ray tracing - Synthetic data generation for AI training - Native ROS 2 and ROS 1 support - Extensive robot asset library - Integration with Isaac Lab for reinforcement learning"
 },
 {
  "chapter": "Week 7",
  "week": 7,
  "title": "NVIDIA Isaac Sim Fundamentals",
  "heading": "System Requirements",
  "url": "/docs/week7/nvidia-isaac-sim",
  "text": "- NVIDIA GPU with RTX or GTX 1080/1080Ti or better - CUDA 11.8 or newer - Ubuntu 20.04 or 22.04 (or Windows 10/11) - 8GB+ RAM (16GB+ recommended)"
 },
 {
  "chapter": "Week 7",
  "week": 7,
  "title": "NVIDIA Isaac Sim Fundamentals",
  "heading": "Installation Methods",
  "url": "/docs/week7/nvidia-isaac-sim",
  "text": "#### Method 1: Docker (Recommended) docker pull nvcr.io/nvidia/isaac-sim:4.0.0 docker run --gpus all -it --rm \\ --network=host \\ --env \"NVIDIA_VISIBLE_DEVICES=all\" \\ --env \"NVIDIA_DRIVER_CAPABILITIES=all\" \\ --volume $HOME/isaac-sim-cache:/isaac-sim-cache \\ nvcr.io/nvidia/isaac-sim:4.0.0 #### Method 2: Isaac Sim on AWS"
 },
 {
  "chapter": "Week 7",
  "week": 7,
  "title": "NVIDIA Isaac Sim Fundamentals",
  "heading": "URDF to Isaac Sim Conversion",
  "url": "/docs/week7/nvidia-isaac-sim",
  "text": "Isaac Sim can import URDF files and convert them to its internal representation: from pxr import UsdGeom, Sdf from omni.isaac.core.utils.nucleus import get_assets_root_path from omni.isaac.core.utils.stage import add_reference_to_stage assets_root_path = get_assets_root_path() if assets_root_path is None: print(\"Could not find Isaac Sim assets. Please check your installation.\") else: # Add a robot to the stage franka_asset_path = assets_root_path + \"/Isaac/Robots/Franka/franka_instanceable.usd\" add_reference_to_stage(usd_path=franka_asset_path, prim_path=\"/World/Franka\")"
 },
 {
  "chapter": "Week 7",
  "week": 7,
  "title": "NVIDIA Isaac Sim Fundamentals",
  "heading": "Custom Robot Definition",
  "url": "/docs/week7/nvidia-isaac-sim",
  "text": "For custom robots, create a USD file with proper joint and link definitions: #usda 1.0 ( doc = \"Custom Robot Definition for Isaac Sim\" metersPerUnit = 0.01 upAxis = \"Y\" ) def Xform \"World\" { def Xform \"Robot\" { # Base link def Xform \"base_link\" { def Sphere \"visual\" { radius = 0.1 } def Sphere \"collision\" { radius = 0.1 } } # First joint (revolute) def PhysicsRevoluteJoint \"joint1\" { PhysicsJointStateAPI.timeSamples = {0: 0} } # First link def Xform \"link1\" { def Capsule \"visual\" { radius = 0.05 height = 0.3 } def Capsule \"collision\" { radius = 0.05 height = 0.3 } } } }"
 },
 {
  "chapter": "Week 7",
  "week": 7,
  "title": "NVIDIA Isaac Sim Fundamentals",
  "heading": "Configuring Physics Properties",
  "url": "/docs/week7/nvidia-isaac-sim",
  "text": "from omni.isaac.core import World from omni.isaac.core.robots import Robot from omni.isaac.core.utils.stage import add_reference_to_stage from omni.isaac.core.prims import RigidPrim, Articulation world = World(stage_units_in_meters=1.0) scene = world.scene scene.add_default_ground_plane() physics_dt = 1.0 / 60.0  # 60 Hz physics update rendering_dt = 1.0 / 60.0  # 60 Hz rendering update world.set_physics_dt(physics_dt) world.set_rendering_dt(rendering_dt) robot = world.scene.add( Robot( prim_path=\"/World/Robot\", name=\"my_robot\", usd_path=\"/path/to/robot.usd\", position=[0, 0, 0.5], orientation=[0, 0, 0, 1] ) )"
 },
 {
  "chapter": "Week 7",
  "week": 7,
  "title": "NVIDIA Isaac Sim Fundamentals",
  "heading": "Material Properties and Friction",
  "url": "/docs/week7/nvidia-isaac-sim",
  "text": "from omni.isaac.core.materials import PhysicsMaterial from omni.isaac.core.prims import RigidPrim material = PhysicsMaterial( prim_path=\"/World/Looks/CustomMaterial\", static_friction=0.5, dynamic_friction=0.4, restitution=0.1  # Bounciness ) rigid_prim = RigidPrim(prim_path=\"/World/Robot/base_link\") rigid_prim.apply_physics_material(material)"
 },
 {
  "chapter": "Week 7",
  "week": 7,
  "title": "NVIDIA Isaac Sim Fundamentals",
  "heading": "RGB Camera Sensor",
  "url": "/docs/week7/nvidia-isaac-sim",
  "text": "from omni.isaac.sensor import Camera camera = Camera( prim_path=\"/World/Robot/camera\", name=\"camera\", position=np.array([0.1, 0.1, 0.1]), orientation=np.array([0, 0, 0, 1]) ) camera.set_focal_length(24.0)  # mm camera.set_horizontal_aperture(20.955)  # mm camera.set_vertical_aperture(15.29)  # mm camera.set_resolution((640, 480)) world.reset() for i in range(100): world.step(render=True) if i % 10 == 0: rgb_image = camera.get_rgb() print(f\"Captured RGB image at step {i}\")"
 },
 {
  "chapter": "Week 7",
  "week": 7,
  "title": "NVIDIA Isaac Sim Fundamentals",
  "heading": "LiDAR Sensor",
  "url": "/docs/week7/nvidia-isaac-sim",
  "text": "from omni.isaac.range_sensor import LidarRtx lidar = LidarRtx( prim_path=\"/World/Robot/lidar\", name=\"my_lidar\", translation=np.array([0.0, 0.0, 0.2]), orientation=np.array([0.0, 0.0, 0.0, 1.0]) ) lidar.set_sensor_param( sensor_horizontal_fov=360.0,  # degrees sensor_vertical_fov=30.0,     # degrees sensor_horizontal_resolution=0.25,  # degrees sensor_vertical_resolution=2.0,     # degrees max_range=50.0  # meters ) world.reset() for i in range(100): world.step(render=True) if i % 10 == 0: # Get LiDAR data lidar_data = lidar.get_linear_depth_data() print(f\"LiDAR data shape: {lidar_data.shape}\")"
 },
 {
  "chapter": "Week 7",
  "week": 7,
  "title": "NVIDIA Isaac Sim Fundamentals",
  "heading": "IMU Sensor",
  "url": "/docs/week7/nvidia-isaac-sim",
  "text": "from omni.isaac.core.sensors import ImuSensor imu = ImuSensor( prim_path=\"/World/Robot/imu\", name=\"imu_sensor\", position=np.array([0.0, 0.0, 0.1]), orientation=np.array([0.0, 0.0, 0.0, 1.0]) ) world.reset() for i in range(100): world.step(render=True) if i % 10 == 0: linear_acceleration = imu.get_linear_acceleration() angular_velocity = imu.get_angular_velocity() print(f\"IMU - Acc: {linear_acceleration}, Vel: {angular_velocity}\")"
 },
 {
  "chapter": "Week 7",
  "week": 7,
  "title": "NVIDIA Isaac Sim Fundamentals",
  "heading": "Setting up ROS Bridge",
  "url": "/docs/week7/nvidia-isaac-sim",
  "text": "from omni.isaac.ros_bridge import ROSBridge ros_bridge = ROSBridge() from sensor_msgs.msg import Image, LaserScan from geometry_msgs.msg import Twist rclpy.init() ros_node = rclpy.create_node('isaac_sim_ros_bridge') cmd_vel_sub = ros_node.create_subscription(Twist, '/cmd_vel', cmd_vel_callback, 10) image_pub = ros_node.create_publisher(Image, '/camera/image_raw', 10) scan_pub = ros_node.create_publisher(LaserScan, '/scan', 10) def cmd_vel_callback(msg): # Process velocity commands from ROS linear_x = msg.linear.x angular_z = msg.angular.z # Apply to robot in Isaac Sim apply_robot_velocity(linear_x, angular_z) def publish_sensor_data(): # Publish camera image rgb_image = camera.get_rgb() ros_image = convert_to_ros_image(rgb_image) image_pub.publish(ros_image) # Publish LiDAR scan lidar_data = lidar.get_linear_depth_data() ros_scan = convert_to_ros_scan(lidar_data) scan_pub.publish(ros_scan)"
 },
 {
  "chapter": "Week 7",
  "week": 7,
  "title": "NVIDIA Isaac Sim Fundamentals",
  "heading": "Isaac Sim ROS Extension",
  "url": "/docs/week7/nvidia-isaac-sim",
  "text": "from omni.isaac.ros_bridge.scripts import ros_bridge_extension ros_bridge_extension.enable_ros_bridge()"
 },
 {
  "chapter": "Week 7",
  "week": 7,
  "title": "NVIDIA Isaac Sim Fundamentals",
  "heading": "Isaac Lab Integration",
  "url": "/docs/week7/nvidia-isaac-sim",
  "text": "Isaac Sim integrates with Isaac Lab for reinforcement learning and robot learning: from omni.isaac.lab_tasks.utils import parse_env_cfg from omni.isaac.lab_tasks.manager_based.locomotion.velocity.config.unitree_a1 import agents env_cfg = parse_env_cfg(\"Unitree-A1-Flat\") env_cfg.scene.num_envs = 16 env_cfg.terminations.time_out = True from omni.isaac.lab.envs import ManagerBasedRLEnv env = ManagerBasedRLEnv(cfg=env_cfg) for i in range(1000): # Generate random actions actions = torch.randn_like(env.action_buffer) # Apply actions and step simulation obs_dict, rew_dict, terminated_dict, truncated_dict, info_dict = env.step(actions) # Check if episode is done if terminated_dict.any() or truncated_dict.any(): env.reset()"
 },
 {
  "chapter": "Week 7",
  "week": 7,
  "title": "NVIDIA Isaac Sim Fundamentals",
  "heading": "Generating Training Data",
  "url": "/docs/week7/nvidia-isaac-sim",
  "text": "from omni.isaac.synthetic_utils import SyntheticDataWriter data_writer = SyntheticDataWriter( output_dir=os.path.join(os.getcwd(), \"synthetic_data\"), num_envs=1, frames_per_instance=100 ) data_writer.add_data_type(\"rgb\", camera) data_writer.add_data_type(\"depth\", depth_camera) data_writer.add_data_type(\"seg\", segmentation_camera) for episode in range(100): # Randomize environment randomize_environment() for frame in range(100): world.step(render=True) # Capture synthetic data data_writer.write_frame(episode, frame)"
 },
 {
  "chapter": "Week 7",
  "week": 7,
  "title": "NVIDIA Isaac Sim Fundamentals",
  "heading": "Hands-on Exercise",
  "url": "/docs/week7/nvidia-isaac-sim",
  "text": "Create a complete Isaac Sim environment: 1. Install Isaac Sim using Docker 2. Create a custom robot asset with proper URDF/USD conversion 3. Add RGB camera, LiDAR, and IMU sensors to the robot 4. Configure physics properties and materials 5. Set up ROS 2 integration 6. Generate synthetic data for AI training 7. Test the simulation with basic movement commands"
 },
 {
  "chapter": "Week 7",
  "week": 7,
  "title": "NVIDIA Isaac Sim Fundamentals",
  "heading": "Review Questions",
  "url": "/docs/week7/nvidia-isaac-sim",
  "text": "1. What are the main advantages of NVIDIA Isaac Sim over other simulation platforms? 2. How does GPU-accelerated physics in Isaac Sim benefit robotics simulation? 3. What is the role of Isaac Lab in the Isaac ecosystem?"
 },
 {
  "chapter": "Week 7",
  "week": 7,
  "title": "NVIDIA Isaac Sim Fundamentals",
  "heading": "Check Your Understanding",
  "url": "/docs/week7/nvidia-isaac-sim",
  "text": "<Quiz quizId=\"isaac-intro\" questions={ISAAC_QUIZZES['isaac-intro'].questions} />"
 },
 {
  "chapter": "Week 7",
  "week": 7,
  "title": "NVIDIA Isaac Sim Fundamentals",
  "heading": "Further Reading",
  "url": "/docs/week7/nvidia-isaac-sim",
  "text": "- [NVIDIA Isaac Sim Documentation](https://docs.omniverse.nvidia.com/isaacsim/latest/index.html) - [Isaac Lab Documentation](https://isaac-sim.github.io/IsaacLab/) - \"GPU Ray Tracing in Unity\" by Sean Larkin"
 },
 {
  "chapter": "Week 8",
  "week": 8,
  "title": "NVIDIA Isaac Platform: AI-Powered Robotics",
  "heading": "",
  "url": "/docs/week8/nvidia-isaac-sim",
  "text": "This chapter covers the NVIDIA Isaac platform, focusing on Isaac Sim for photorealistic simulation, Isaac ROS for hardware-accelerated perception, and reinforcement learning for robot control as specified in the course details."
 },
 {
  "chapter": "Week 8",
  "week": 8,
  "title": "NVIDIA Isaac Platform: AI-Powered Robotics",
  "heading": "Learning Objectives",
  "url": "/docs/week8/nvidia-isaac-sim",
  "text": "By the end of this week, you will be able to: - Set up and configure NVIDIA Isaac Sim for photorealistic simulation - Implement Isaac ROS for hardware-accelerated perception and navigation - Use Isaac Sim for synthetic data generation and training - Apply reinforcement learning techniques for robot control - Understand sim-to-real transfer techniques"
 },
 {
  "chapter": "Week 8",
  "week": 8,
  "title": "NVIDIA Isaac Platform: AI-Powered Robotics",
  "heading": "Prerequisites",
  "url": "/docs/week8/nvidia-isaac-sim",
  "text": "- Understanding of simulation environments (Weeks 6-7) - Basic knowledge of NVIDIA GPU computing - Understanding of ROS 2 concepts (Weeks 3-5) - Familiarity with Unity integration (Week 7)"
 },
 {
  "chapter": "Week 8",
  "week": 8,
  "title": "NVIDIA Isaac Platform: AI-Powered Robotics",
  "heading": "Introduction to NVIDIA Isaac Platform",
  "url": "/docs/week8/nvidia-isaac-sim",
  "text": "The NVIDIA Isaac platform is a comprehensive robotics platform that provides: - **Isaac Sim**: GPU-accelerated simulation with photorealistic rendering - **Isaac ROS**: Hardware-accelerated perception and navigation packages - **Isaac Lab**: Reinforcement learning and imitation learning framework - **Isaac Apps**: Pre-built applications for common robotics tasks"
 },
 {
  "chapter": "Week 8",
  "week": 8,
  "title": "NVIDIA Isaac Platform: AI-Powered Robotics",
  "heading": "Key Features",
  "url": "/docs/week8/nvidia-isaac-sim",
  "text": "- GPU-accelerated physics simulation using PhysX - RTX ray tracing for photorealistic rendering - Synthetic data generation for AI training - Native ROS 2 integration - Extensive robot asset library - Reinforcement learning support"
 },
 {
  "chapter": "Week 8",
  "week": 8,
  "title": "NVIDIA Isaac Platform: AI-Powered Robotics",
  "heading": "System Requirements",
  "url": "/docs/week8/nvidia-isaac-sim",
  "text": "- NVIDIA GPU with RTX or GTX 1080/1080Ti or better - CUDA 11.8 or newer - Ubuntu 20.04 or 22.04 (or Windows 10/11) - 8GB+ RAM (16GB+ recommended)"
 },
 {
  "chapter": "Week 8",
  "week": 8,
  "title": "NVIDIA Isaac Platform: AI-Powered Robotics",
  "heading": "Installation Methods",
  "url": "/docs/week8/nvidia-isaac-sim",
  "text": "#### Method 1: Isaac Sim via Omniverse Launcher #### Method 2: Docker Installation docker pull nvcr.io/nvidia/isaac-sim:4.0.0 docker run --gpus all -it --rm \\ --network=host \\ --env \"NVIDIA_VISIBLE_DEVICES=all\" \\ --env \"NVIDIA_DRIVER_CAPABILITIES=all\" \\ --volume $HOME/isaac-sim-cache:/isaac-sim-cache \\ nvcr.io/nvidia/isaac-sim:4.0.0"
 },
 {
  "chapter": "Week 8",
  "week": 8,
  "title": "NVIDIA Isaac Platform: AI-Powered Robotics",
  "heading": "Getting Started with Isaac Sim",
  "url": "/docs/week8/nvidia-isaac-sim",
  "text": "from pxr import UsdGeom, Sdf from omni.isaac.core import World from omni.isaac.core.utils.stage import add_reference_to_stage from omni.isaac.core.utils.nucleus import get_assets_root_path from omni.isaac.core.robots import Robot world = World(stage_units_in_meters=1.0) assets_root_path = get_assets_root_path() if assets_root_path is None: print(\"Could not find Isaac Sim assets. Please check your installation.\") franka_asset_path = assets_root_path + \"/Isaac/Robots/Franka/franka_instanceable.usd\" add_reference_to_stage(usd_path=franka_asset_path, prim_path=\"/World/Franka\") ground_plane = world.scene.add_default_ground_plane() world.reset()"
 },
 {
  "chapter": "Week 8",
  "week": 8,
  "title": "NVIDIA Isaac Platform: AI-Powered Robotics",
  "heading": "Creating Custom Robot Assets",
  "url": "/docs/week8/nvidia-isaac-sim",
  "text": "For custom robots, you can create USD files that define the robot structure: #usda 1.0 ( doc = \"Custom Mobile Robot Definition\" metersPerUnit = 0.01 upAxis = \"Y\" ) def Xform \"World\" { def Xform \"MobileRobot\" { # Chassis def Xform \"chassis\" { def Sphere \"visual\" { radius = 0.2 } def Sphere \"collision\" { radius = 0.2 } } # Left wheel joint def PhysicsRevoluteJoint \"left_wheel_joint\" { PhysicsJointStateAPI.timeSamples = {0: 0} } # Left wheel def Xform \"left_wheel\" { def Capsule \"visual\" { radius = 0.1 height = 0.05 } def Capsule \"collision\" { radius = 0.1 height = 0.05 } } # Right wheel joint def PhysicsRevoluteJoint \"right_wheel_joint\" { PhysicsJointStateAPI.timeSamples = {0: 0} } # Right wheel def Xform \"right_wheel\" { def Capsule \"visual\" { radius = 0.1 height = 0.05 } def Capsule \"collision\" { radius = 0.1 height = 0.05 } } } }"
 },
 {
  "chapter": "Week 8",
  "week": 8,
  "title": "NVIDIA Isaac Platform: AI-Powered Robotics",
  "heading": "Physics Simulation Configuration",
  "url": "/docs/week8/nvidia-isaac-sim",
  "text": "from omni.isaac.core import World from omni.isaac.core.physics import PhysicsSchema from omni.isaac.core.prims import RigidPrim, Articulation from omni.isaac.core.materials import PhysicsMaterial world = World( stage_units_in_meters=1.0, physics_dt=1.0/60.0,  # 60 Hz physics update rendering_dt=1.0/60.0  # 60 Hz rendering update ) scene = world.scene scene.add_default_ground_plane() physics_scene = world.scene.get_physics_context() physics_scene.set_gravity(9.81)  # Set gravity material = PhysicsMaterial( prim_path=\"/World/Looks/RobotMaterial\", static_friction=0.5, dynamic_friction=0.4, restitution=0.1  # Bounciness ) def apply_material_to_robot(): \"\"\"Apply custom physics material to robot parts\"\"\" # Apply material to chassis chassis_prim = world.scene.get_object(\"chassis\") if chassis_prim: chassis_prim.apply_physics_material(material) apply_material_to_robot()"
 },
 {
  "chapter": "Week 8",
  "week": 8,
  "title": "NVIDIA Isaac Platform: AI-Powered Robotics",
  "heading": "Isaac ROS Integration",
  "url": "/docs/week8/nvidia-isaac-sim",
  "text": "Isaac ROS provides hardware-accelerated perception and navigation packages:"
 },
 {
  "chapter": "Week 8",
  "week": 8,
  "title": "NVIDIA Isaac Platform: AI-Powered Robotics",
  "heading": "Installing Isaac ROS",
  "url": "/docs/week8/nvidia-isaac-sim",
  "text": "sudo apt update sudo apt install ros-humble-isaac-ros-* ros-humble-isaac-ros-navigation ros2 run isaac_ros_apriltag isaac_ros_apriltag_node"
 },
 {
  "chapter": "Week 8",
  "week": 8,
  "title": "NVIDIA Isaac Platform: AI-Powered Robotics",
  "heading": "Isaac ROS Perception Pipeline",
  "url": "/docs/week8/nvidia-isaac-sim",
  "text": "from rclpy.node import Node from sensor_msgs.msg import Image, CameraInfo from geometry_msgs.msg import Twist from nav_msgs.msg import Odometry from cv_bridge import CvBridge class IsaacROSPipeline(Node): def __init__(self): super().__init__('isaac_ros_pipeline') # Initialize CV bridge self.cv_bridge = CvBridge() # Publishers and subscribers self.image_sub = self.create_subscription( Image, '/camera/image_raw', self.image_callback, 10 ) self.camera_info_sub = self.create_subscription( CameraInfo, '/camera/camera_info', self.camera_info_callback, 10 ) self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10) self.odom_pub = self.create_publisher(Odometry, '/odom', 10) # Isaac ROS specific publishers/subscribers self.apriltag_sub = self.create_subscription( AprilTagDetectionArray, '/isaac_ros/apriltag_detections', self.apriltag_callback, 10 ) self.dnn_sub = self.create_subscription( Detection2DArray, '/isaac_ros/dnn_detections', self.dnn_callback, 10 ) # Processing parameters self.last_image = None self.camera_intrinsics = None"
 },
 {
  "chapter": "Week 8",
  "week": 8,
  "title": "NVIDIA Isaac Platform: AI-Powered Robotics",
  "heading": "Isaac ROS Perception Pipeline",
  "url": "/docs/week8/nvidia-isaac-sim",
  "text": "10 ) self.dnn_sub = self.create_subscription( Detection2DArray, '/isaac_ros/dnn_detections', self.dnn_callback, 10 ) # Processing parameters self.last_image = None self.camera_intrinsics = None def image_callback(self, msg): \"\"\"Process camera image with Isaac ROS acceleration\"\"\" try: # Convert ROS image to OpenCV format cv_image = self.cv_bridge.imgmsg_to_cv2(msg, \"bgr8\") # In Isaac ROS, this would be processed by hardware-accelerated nodes # For example, fed into Isaac ROS DNN nodes for object detection self.last_image = cv_image # Process with Isaac ROS perception pipeline self.process_isaac_ros_pipeline(cv_image) except Exception as e: self.get_logger().error(f'Error processing image: {e}') def camera_info_callback(self, msg): \"\"\"Process camera intrinsics\"\"\" self.camera_intrinsics = np.array(msg.k).reshape(3, 3) def apriltag_callback(self, msg): \"\"\"Process AprilTag detections from Isaac ROS\"\"\" for detection in msg.detections: # Isaac ROS provides accurate pose estimation pose = detection.pose.pose.pose self.get_logger().info(f'Detected tag {detection.id} at position: {pose.position}')"
 },
 {
  "chapter": "Week 8",
  "week": 8,
  "title": "NVIDIA Isaac Platform: AI-Powered Robotics",
  "heading": "Isaac ROS Perception Pipeline",
  "url": "/docs/week8/nvidia-isaac-sim",
  "text": "for detection in msg.detections: # Isaac ROS provides accurate pose estimation pose = detection.pose.pose.pose self.get_logger().info(f'Detected tag {detection.id} at position: {pose.position}') def dnn_callback(self, msg): \"\"\"Process DNN detections from Isaac ROS\"\"\" for detection in msg.detections: bbox = detection.bbox results = detection.results for result in results: if result.score > 0.5:  # Confidence threshold self.get_logger().info(f'Detected {result.hypothesis.class_name} with confidence {result.hypothesis.score}') def process_isaac_ros_pipeline(self, image): \"\"\"Process image through Isaac ROS pipeline\"\"\" # This would typically involve: # 1. Feeding image to Isaac ROS DNN nodes (TensorRT acceleration) # 2. Processing through Isaac ROS VSLAM nodes (hardware acceleration) # 3. Using Isaac ROS navigation stack for path planning # For demonstration, we'll just log the image dimensions height, width, channels = image.shape self.get_logger().info(f'Processed image: {width}x{height}x{channels}') def main(): rclpy.init() pipeline = IsaacROSPipeline()"
 },
 {
  "chapter": "Week 8",
  "week": 8,
  "title": "NVIDIA Isaac Platform: AI-Powered Robotics",
  "heading": "Isaac ROS Perception Pipeline",
  "url": "/docs/week8/nvidia-isaac-sim",
  "text": "just log the image dimensions height, width, channels = image.shape self.get_logger().info(f'Processed image: {width}x{height}x{channels}') def main(): rclpy.init() pipeline = IsaacROSPipeline() try: rclpy.spin(pipeline) except KeyboardInterrupt: pipeline.get_logger().info('Shutting down Isaac ROS pipeline') finally: pipeline.destroy_node() rclpy.shutdown()"
 },
 {
  "chapter": "Week 8",
  "week": 8,
  "title": "NVIDIA Isaac Platform: AI-Powered Robotics",
  "heading": "Isaac ROS VSLAM (Visual SLAM)",
  "url": "/docs/week8/nvidia-isaac-sim",
  "text": "from rclpy.node import Node from sensor_msgs.msg import Image, Imu from nav_msgs.msg import Odometry from geometry_msgs.msg import PoseStamped from visualization_msgs.msg import MarkerArray class IsaacVSLAMNode(Node): def __init__(self): super().__init__('isaac_vs_lam_node') # Isaac ROS VSLAM specific publishers/subscribers self.left_image_sub = self.create_subscription( Image, '/stereo_camera/left/image_rect_color', self.left_image_callback, 10 ) self.right_image_sub = self.create_subscription( Image, '/stereo_camera/right/image_rect_color', self.right_image_callback, 10 ) self.imu_sub = self.create_subscription( Imu, '/imu/data', self.imu_callback, 10 ) # Pose estimation from VSLAM self.pose_pub = self.create_publisher(PoseStamped, '/isaac_ros/vslam/pose', 10) self.odom_pub = self.create_publisher(Odometry, '/isaac_ros/vslam/odometry', 10) # Feature markers for visualization self.marker_pub = self.create_publisher(MarkerArray, '/isaac_ros/vslam/features', 10) # Processing state self.left_image = None self.right_image = None self.imu_data = None self.last_pose = None"
 },
 {
  "chapter": "Week 8",
  "week": 8,
  "title": "NVIDIA Isaac Platform: AI-Powered Robotics",
  "heading": "Isaac ROS VSLAM (Visual SLAM)",
  "url": "/docs/week8/nvidia-isaac-sim",
  "text": "self.marker_pub = self.create_publisher(MarkerArray, '/isaac_ros/vslam/features', 10) # Processing state self.left_image = None self.right_image = None self.imu_data = None self.last_pose = None def left_image_callback(self, msg): \"\"\"Process left camera image for stereo VSLAM\"\"\" self.left_image = msg self.process_stereo_pair() def right_image_callback(self, msg): \"\"\"Process right camera image for stereo VSLAM\"\"\" self.right_image = msg self.process_stereo_pair() def imu_callback(self, msg): \"\"\"Process IMU data for sensor fusion\"\"\" self.imu_data = msg # IMU data improves VSLAM accuracy and robustness def process_stereo_pair(self): \"\"\"Process stereo images for VSLAM using Isaac ROS\"\"\" if self.left_image is None or self.right_image is None: return # In Isaac ROS, this would use hardware-accelerated stereo matching # and visual-inertial odometry algorithms try: # Isaac ROS provides optimized stereo VSLAM # This is a simplified representation current_pose = self.compute_stereo_pose( self.left_image, self.right_image, self.imu_data ) if current_pose is not None: self.publish_pose(current_pose) except Exception as e: self.get_logger().error(f'Error in stereo processing: {e}')"
 },
 {
  "chapter": "Week 8",
  "week": 8,
  "title": "NVIDIA Isaac Platform: AI-Powered Robotics",
  "heading": "Isaac ROS VSLAM (Visual SLAM)",
  "url": "/docs/week8/nvidia-isaac-sim",
  "text": "self.left_image, self.right_image, self.imu_data ) if current_pose is not None: self.publish_pose(current_pose) except Exception as e: self.get_logger().error(f'Error in stereo processing: {e}') def compute_stereo_pose(self, left_img, right_img, imu_data): \"\"\"Compute pose using Isaac ROS VSLAM (simulated)\"\"\" # In Isaac ROS, this would call hardware-accelerated VSLAM algorithms # For demonstration, we'll return a simulated pose current_time = time.time() # Simulate pose computation pose = PoseStamped() pose.header.stamp = self.get_clock().now().to_msg() pose.header.frame_id = 'map' # Simulated movement pose.pose.position.x = current_time * 0.1  # Move forward slowly pose.pose.position.y = 0.0 pose.pose.position.z = 0.0 # Unit quaternion (no rotation) pose.pose.orientation.x = 0.0 pose.pose.orientation.y = 0.0 pose.pose.orientation.z = 0.0 pose.pose.orientation.w = 1.0 return pose def publish_pose(self, pose): \"\"\"Publish computed pose\"\"\" self.pose_pub.publish(pose) # Also publish as odometry odom = Odometry() odom.header = pose.header odom.pose.pose = pose.pose self.odom_pub.publish(odom) def main(): rclpy.init() vs_lam_node = IsaacVSLAMNode()"
 },
 {
  "chapter": "Week 8",
  "week": 8,
  "title": "NVIDIA Isaac Platform: AI-Powered Robotics",
  "heading": "Isaac ROS VSLAM (Visual SLAM)",
  "url": "/docs/week8/nvidia-isaac-sim",
  "text": "# Also publish as odometry odom = Odometry() odom.header = pose.header odom.pose.pose = pose.pose self.odom_pub.publish(odom) def main(): rclpy.init() vs_lam_node = IsaacVSLAMNode() try: rclpy.spin(vs_lam_node) except KeyboardInterrupt: vs_lam_node.get_logger().info('Shutting down Isaac VSLAM node') finally: vs_lam_node.destroy_node() rclpy.shutdown()"
 },
 {
  "chapter": "Week 8",
  "week": 8,
  "title": "NVIDIA Isaac Platform: AI-Powered Robotics",
  "heading": "Setting up Synthetic Data Capture",
  "url": "/docs/week8/nvidia-isaac-sim",
  "text": "from omni.isaac.synthetic_utils import SyntheticDataHelper from PIL import Image class IsaacSyntheticDataGenerator: def __init__(self, output_dir=\"synthetic_data\"): self.output_dir = output_dir self.sd_helper = SyntheticDataHelper() # Create output directory os.makedirs(output_dir, exist_ok=True) # Initialize capture parameters self.capture_rgb = True self.capture_depth = True self.capture_segmentation = True self.capture_bboxes = True # Randomization parameters self.lighting_randomizer = LightingRandomizer() self.texture_randomizer = TextureRandomizer() self.object_randomizer = ObjectRandomizer() def setup_capture(self): \"\"\"Setup synthetic data capture\"\"\" # Configure synthetic data streams self.sd_helper.set_camera_params( camera_prim=\"/World/Robot/Camera\", width=640, height=480, fov=60.0 ) # Enable data streams self.sd_helper.enable_stream(\"rgb\", self.capture_rgb) self.sd_helper.enable_stream(\"depth\", self.capture_depth) self.sd_helper.enable_stream(\"instance_segmentation\", self.capture_segmentation) self.sd_helper.enable_stream(\"bounding_box_2d_tight\", self.capture_bboxes)"
 },
 {
  "chapter": "Week 8",
  "week": 8,
  "title": "NVIDIA Isaac Platform: AI-Powered Robotics",
  "heading": "Setting up Synthetic Data Capture",
  "url": "/docs/week8/nvidia-isaac-sim",
  "text": "self.capture_depth) self.sd_helper.enable_stream(\"instance_segmentation\", self.capture_segmentation) self.sd_helper.enable_stream(\"bounding_box_2d_tight\", self.capture_bboxes) def generate_dataset(self, num_samples=1000): \"\"\"Generate synthetic dataset with randomization\"\"\" from omni.isaac.core import World from omni.isaac.core.utils.stage import add_reference_to_stage from omni.isaac.core.utils.nucleus import get_assets_root_path # Create world world = World(stage_units_in_meters=1.0) world.reset() # Add objects to stage assets_root_path = get_assets_root_path() if assets_root_path: # Add random objects to scene self.add_random_objects(world, assets_root_path) # Generate samples for i in range(num_samples): # Randomize environment self.randomize_environment() # Capture data data = self.sd_helper.get_data() # Save data self.save_sample(data, i) # Step simulation world.step(render=True) if i % 100 == 0: print(f\"Generated {i}/{num_samples} samples\")"
 },
 {
  "chapter": "Week 8",
  "week": 8,
  "title": "NVIDIA Isaac Platform: AI-Powered Robotics",
  "heading": "Setting up Synthetic Data Capture",
  "url": "/docs/week8/nvidia-isaac-sim",
  "text": "# Capture data data = self.sd_helper.get_data() # Save data self.save_sample(data, i) # Step simulation world.step(render=True) if i % 100 == 0: print(f\"Generated {i}/{num_samples} samples\") def add_random_objects(self, world, assets_root_path): \"\"\"Add random objects to the scene\"\"\" # Example objects to add object_paths = [ \"/Isaac/Props/KITTea/kitchen_counter.usd\", \"/Isaac/Props/KITTea/mixer.usd\", \"/Isaac/Props/KITTea/can_opener.usd\", ] for i, obj_path in enumerate(object_paths): full_path = assets_root_path + obj_path position = [random.uniform(-2, 2), 0, random.uniform(-2, 2)] add_reference_to_stage( usd_path=full_path, prim_path=f\"/World/Object_{i}\", position=position ) def randomize_environment(self): \"\"\"Randomize lighting, textures, and object positions\"\"\" self.lighting_randomizer.randomize() self.texture_randomizer.randomize() self.object_randomizer.randomize() def save_sample(self, data, sample_id): \"\"\"Save synthetic data sample\"\"\" sample_dir = os.path.join(self.output_dir, f\"sample_{sample_id:06d}\") os.makedirs(sample_dir, exist_ok=True)"
 },
 {
  "chapter": "Week 8",
  "week": 8,
  "title": "NVIDIA Isaac Platform: AI-Powered Robotics",
  "heading": "Setting up Synthetic Data Capture",
  "url": "/docs/week8/nvidia-isaac-sim",
  "text": "def save_sample(self, data, sample_id): \"\"\"Save synthetic data sample\"\"\" sample_dir = os.path.join(self.output_dir, f\"sample_{sample_id:06d}\") os.makedirs(sample_dir, exist_ok=True) # Save RGB image if \"rgb\" in data and self.capture_rgb: rgb_img = data[\"rgb\"] rgb_path = os.path.join(sample_dir, \"rgb.png\") # Save RGB image self.save_image(rgb_img, rgb_path) # Save depth if \"depth\" in data and self.capture_depth: depth_img = data[\"depth\"] depth_path = os.path.join(sample_dir, \"depth.npy\") np.save(depth_path, depth_img) # Save segmentation if \"instance_segmentation\" in data and self.capture_segmentation: seg_img = data[\"instance_segmentation\"] seg_path = os.path.join(sample_dir, \"segmentation.png\") self.save_image(seg_img, seg_path) # Save bounding boxes if \"bounding_box_2d_tight\" in data and self.capture_bboxes: bboxes = data[\"bounding_box_2d_tight\"] bbox_path = os.path.join(sample_dir, \"bboxes.json\") self.save_bboxes(bboxes, bbox_path) def save_image(self, image, path): \"\"\"Save an image array to a PNG file.\"\"\" Image.fromarray(np.asarray(image)).save(path)"
 },
 {
  "chapter": "Week 8",
  "week": 8,
  "title": "NVIDIA Isaac Platform: AI-Powered Robotics",
  "heading": "Setting up Synthetic Data Capture",
  "url": "/docs/week8/nvidia-isaac-sim",
  "text": "= os.path.join(sample_dir, \"bboxes.json\") self.save_bboxes(bboxes, bbox_path) def save_image(self, image, path): \"\"\"Save an image array to a PNG file.\"\"\" Image.fromarray(np.asarray(image)).save(path) def save_bboxes(self, bboxes, path): \"\"\"Save bounding boxes to JSON file\"\"\" bbox_data = [] for bbox in bboxes: bbox_data.append({ \"x\": bbox[\"x\"], \"y\": bbox[\"y\"], \"width\": bbox[\"width\"], \"height\": bbox[\"height\"], \"class\": bbox.get(\"class\", \"unknown\") }) with open(path, 'w') as f: json.dump(bbox_data, f) class LightingRandomizer: \"\"\"Randomize lighting conditions\"\"\" def randomize(self): # Randomize lighting parameters pass class TextureRandomizer: \"\"\"Randomize textures and materials\"\"\" def randomize(self): # Randomize textures pass class ObjectRandomizer: \"\"\"Randomize object positions and orientations\"\"\" def randomize(self): # Randomize object poses pass"
 },
 {
  "chapter": "Week 8",
  "week": 8,
  "title": "NVIDIA Isaac Platform: AI-Powered Robotics",
  "heading": "Reinforcement Learning with Isaac Lab",
  "url": "/docs/week8/nvidia-isaac-sim",
  "text": "Isaac Lab provides a framework for reinforcement learning and imitation learning in robotics: from typing import Dict, Tuple, Optional class RobotPolicyNetwork(nn.Module): \"\"\"Neural network policy for robot control\"\"\" def __init__(self, state_dim: int, action_dim: int, hidden_dim: int = 256): super(RobotPolicyNetwork, self).__init__() self.network = nn.Sequential( nn.Linear(state_dim, hidden_dim), nn.ReLU(), nn.Linear(hidden_dim, hidden_dim), nn.ReLU(), nn.Linear(hidden_dim, hidden_dim), nn.ReLU(), nn.Linear(hidden_dim, action_dim), nn.Tanh()  # Actions are bounded to [-1, 1] ) def forward(self, state: torch.Tensor) -> torch.Tensor: return self.network(state) class IsaacRLAgent: \"\"\"Reinforcement Learning agent for robot control\"\"\" def __init__(self, state_dim: int, action_dim: int, learning_rate: float = 3e-4): self.state_dim = state_dim self.action_dim = action_dim self.learning_rate = learning_rate # Neural networks self.policy_net = RobotPolicyNetwork(state_dim, action_dim) self.target_net = RobotPolicyNetwork(state_dim, action_dim) self.optimizer = optim.Adam(self.policy_net.parameters(), lr=learning_rate)"
 },
 {
  "chapter": "Week 8",
  "week": 8,
  "title": "NVIDIA Isaac Platform: AI-Powered Robotics",
  "heading": "Reinforcement Learning with Isaac Lab",
  "url": "/docs/week8/nvidia-isaac-sim",
  "text": "self.policy_net = RobotPolicyNetwork(state_dim, action_dim) self.target_net = RobotPolicyNetwork(state_dim, action_dim) self.optimizer = optim.Adam(self.policy_net.parameters(), lr=learning_rate) # Training parameters self.gamma = 0.99  # Discount factor self.epsilon = 1.0  # Exploration rate self.epsilon_decay = 0.995 self.epsilon_min = 0.01 self.tau = 0.005  # Soft update parameter # Replay buffer self.replay_buffer = [] self.buffer_capacity = 100000 self.batch_size = 32 # Update target network self.update_target_network() def select_action(self, state: np.ndarray, training: bool = True) -> np.ndarray: \"\"\"Select action using epsilon-greedy policy\"\"\" state_tensor = torch.FloatTensor(state).unsqueeze(0) if training and np.random.random() < self.epsilon: # Random action for exploration action = np.random.uniform(-1, 1, self.action_dim) else: # Greedy action from policy with torch.no_grad(): action_tensor = self.policy_net(state_tensor) action = action_tensor.cpu().numpy()[0] return action"
 },
 {
  "chapter": "Week 8",
  "week": 8,
  "title": "NVIDIA Isaac Platform: AI-Powered Robotics",
  "heading": "Reinforcement Learning with Isaac Lab",
  "url": "/docs/week8/nvidia-isaac-sim",
  "text": "= np.random.uniform(-1, 1, self.action_dim) else: # Greedy action from policy with torch.no_grad(): action_tensor = self.policy_net(state_tensor) action = action_tensor.cpu().numpy()[0] return action def store_transition(self, state: np.ndarray, action: np.ndarray, reward: float, next_state: np.ndarray, done: bool): \"\"\"Store transition in replay buffer\"\"\" transition = (state, action, reward, next_state, done) self.replay_buffer.append(transition) if len(self.replay_buffer) > self.buffer_capacity: self.replay_buffer.pop(0) def train(self): \"\"\"Train the policy network\"\"\" if len(self.replay_buffer) < self.batch_size: return # Sample batch from replay buffer batch_indices = np.random.choice(len(self.replay_buffer), self.batch_size, replace=False) batch = [self.replay_buffer[i] for i in batch_indices] # Unpack batch states = torch.FloatTensor([t[0] for t in batch]) actions = torch.FloatTensor([t[1] for t in batch]) rewards = torch.FloatTensor([t[2] for t in batch]) next_states = torch.FloatTensor([t[3] for t in batch]) dones = torch.BoolTensor([t[4] for t in batch])"
 },
 {
  "chapter": "Week 8",
  "week": 8,
  "title": "NVIDIA Isaac Platform: AI-Powered Robotics",
  "heading": "Reinforcement Learning with Isaac Lab",
  "url": "/docs/week8/nvidia-isaac-sim",
  "text": "= torch.FloatTensor([t[1] for t in batch]) rewards = torch.FloatTensor([t[2] for t in batch]) next_states = torch.FloatTensor([t[3] for t in batch]) dones = torch.BoolTensor([t[4] for t in batch]) # Compute target Q-values with torch.no_grad(): next_actions = self.target_net(next_states) next_q_values = self.target_net(next_states) target_q_values = rewards + (self.gamma * next_q_values * (~dones)) # Compute current Q-values current_q_values = self.policy_net(states) # Compute loss loss = nn.MSELoss()(current_q_values, target_q_values) # Optimize self.optimizer.zero_grad() loss.backward() self.optimizer.step() # Decay exploration if self.epsilon > self.epsilon_min: self.epsilon *= self.epsilon_decay def update_target_network(self): \"\"\"Update target network with soft update\"\"\" for target_param, param in zip(self.target_net.parameters(), self.policy_net.parameters()): target_param.data.copy_(self.tau * param.data + (1 - self.tau) * target_param.data)"
 },
 {
  "chapter": "Week 8",
  "week": 8,
  "title": "NVIDIA Isaac Platform: AI-Powered Robotics",
  "heading": "Reinforcement Learning with Isaac Lab",
  "url": "/docs/week8/nvidia-isaac-sim",
  "text": "with soft update\"\"\" for target_param, param in zip(self.target_net.parameters(), self.policy_net.parameters()): target_param.data.copy_(self.tau * param.data + (1 - self.tau) * target_param.data) def save_model(self, filepath: str): \"\"\"Save the trained model\"\"\" torch.save({ 'policy_net_state_dict': self.policy_net.state_dict(), 'target_net_state_dict': self.target_net.state_dict(), 'optimizer_state_dict': self.optimizer.state_dict(), 'epsilon': self.epsilon }, filepath) def load_model(self, filepath: str): \"\"\"Load a trained model\"\"\" checkpoint = torch.load(filepath) self.policy_net.load_state_dict(checkpoint['policy_net_state_dict']) self.target_net.load_state_dict(checkpoint['target_net_state_dict']) self.optimizer.load_state_dict(checkpoint['optimizer_state_dict']) self.epsilon = checkpoint['epsilon'] class IsaacRLTrainingEnvironment: \"\"\"Training environment for RL agent in Isaac Sim\"\"\" def __init__(self): # In Isaac Sim, this would connect to the simulation environment self.world = None self.robot = None self.episode_step = 0 self.max_episode_steps = 1000 self.goal_position = np.array([5.0, 5.0])  # Goal the robot navigates to"
 },
 {
  "chapter": "Week 8",
  "week": 8,
  "title": "NVIDIA Isaac Platform: AI-Powered Robotics",
  "heading": "Reinforcement Learning with Isaac Lab",
  "url": "/docs/week8/nvidia-isaac-sim",
  "text": "connect to the simulation environment self.world = None self.robot = None self.episode_step = 0 self.max_episode_steps = 1000 self.goal_position = np.array([5.0, 5.0])  # Goal the robot navigates to # Initialize RL agent # State: [robot_x, robot_y, robot_theta, goal_x, goal_y, lidar_readings...] # Action: [linear_velocity, angular_velocity] self.agent = IsaacRLAgent(state_dim=365, action_dim=2)  # Example dimensions def reset(self) -> np.ndarray: \"\"\"Reset the environment\"\"\" # In Isaac Sim, this would reset robot position, goal, obstacles self.episode_step = 0 # Initial state: robot at the origin, goal as set above, lidar readings zero state = np.zeros(365) state[0:3] = [0.0, 0.0, 0.0]     # robot x, y, heading state[3:5] = self.goal_position  # goal x, y # state[5:] stays zero: no lidar readings yet return state def step(self, action: np.ndarray) -> Tuple[np.ndarray, float, bool, Dict]: \"\"\"Execute action in environment\"\"\" # In Isaac Sim, this would: # 1. Apply action to robot # 2. Step simulation # 3. Get new observations # 4. Compute reward # 5. Check if episode is done"
 },
 {
  "chapter": "Week 8",
  "week": 8,
  "title": "NVIDIA Isaac Platform: AI-Powered Robotics",
  "heading": "Reinforcement Learning with Isaac Lab",
  "url": "/docs/week8/nvidia-isaac-sim",
  "text": "Dict]: \"\"\"Execute action in environment\"\"\" # In Isaac Sim, this would: # 1. Apply action to robot # 2. Step simulation # 3. Get new observations # 4. Compute reward # 5. Check if episode is done # Stand-in for the simulator step: in a real run the simulator # returns the next observation. Here we use random values only # to show the data flow of reset -> step -> reward. next_state = np.random.random(365)  # Stand-in observation, not a real sensor reading reward = self.compute_reward()  # Reward function done = self.episode_step >= self.max_episode_steps info = {} self.episode_step += 1 return next_state, reward, done, info def compute_reward(self) -> float: \"\"\"Compute reward based on current state\"\"\" # Example reward: positive for getting closer to goal, negative for collisions reward = 0.0 # Add your reward logic here # Positive reward for progress toward goal # Negative reward for collisions or going off track return reward def train_episode(self) -> float: \"\"\"Train for one episode\"\"\" state = self.reset() total_reward = 0.0 for step in range(self.max_episode_steps): # Select action action = self.agent.select_action(state)"
 },
 {
  "chapter": "Week 8",
  "week": 8,
  "title": "NVIDIA Isaac Platform: AI-Powered Robotics",
  "heading": "Reinforcement Learning with Isaac Lab",
  "url": "/docs/week8/nvidia-isaac-sim",
  "text": "train_episode(self) -> float: \"\"\"Train for one episode\"\"\" state = self.reset() total_reward = 0.0 for step in range(self.max_episode_steps): # Select action action = self.agent.select_action(state) # Execute action next_state, reward, done, info = self.step(action) # Store transition self.agent.store_transition(state, action, reward, next_state, done) # Train agent self.agent.train() # Update state state = next_state total_reward += reward if done: break return total_reward def run_training(): \"\"\"Run RL training loop\"\"\" env = IsaacRLTrainingEnvironment() num_episodes = 1000 for episode in range(num_episodes): total_reward = env.train_episode() if episode % 100 == 0: print(f\"Episode {episode}, Average Reward: {total_reward}\") # Update target network periodically env.agent.update_target_network() # Save model periodically if episode % 500 == 0: env.agent.save_model(f\"rl_model_episode_{episode}.pth\") print(\"Training completed!\") if __name__ == \"__main__\": run_training()"
 },
 {
  "chapter": "Week 8",
  "week": 8,
  "title": "NVIDIA Isaac Platform: AI-Powered Robotics",
  "heading": "Sim-to-Real Transfer Techniques",
  "url": "/docs/week8/nvidia-isaac-sim",
  "text": "Sim-to-real transfer is crucial for deploying simulation-trained models to real robots: from typing import Dict, List, Tuple class DomainRandomization: \"\"\"Domain randomization techniques for sim-to-real transfer\"\"\" def __init__(self): self.randomization_params = { 'lighting': { 'intensity_range': (0.5, 2.0), 'color_temperature_range': (3000, 8000) }, 'textures': { 'roughness_range': (0.0, 1.0), 'metallic_range': (0.0, 1.0) }, 'dynamics': { 'friction_range': (0.1, 1.0), 'restitution_range': (0.0, 0.5) }, 'sensor_noise': { 'gaussian_std_range': (0.0, 0.1), 'dropout_prob_range': (0.0, 0.05) } } def randomize_lighting(self, scene): \"\"\"Randomize lighting conditions\"\"\" intensity = np.random.uniform( self.randomization_params['lighting']['intensity_range'][0], self.randomization_params['lighting']['intensity_range'][1] ) # Apply randomized lighting to scene pass"
 },
 {
  "chapter": "Week 8",
  "week": 8,
  "title": "NVIDIA Isaac Platform: AI-Powered Robotics",
  "heading": "Sim-to-Real Transfer Techniques",
  "url": "/docs/week8/nvidia-isaac-sim",
  "text": "intensity = np.random.uniform( self.randomization_params['lighting']['intensity_range'][0], self.randomization_params['lighting']['intensity_range'][1] ) # Apply randomized lighting to scene pass def randomize_textures(self, objects): \"\"\"Randomize object textures\"\"\" for obj in objects: roughness = np.random.uniform( self.randomization_params['textures']['roughness_range'][0], self.randomization_params['textures']['roughness_range'][1] ) metallic = np.random.uniform( self.randomization_params['textures']['metallic_range'][0], self.randomization_params['textures']['metallic_range'][1] ) # Apply randomized material properties pass def randomize_dynamics(self, robot): \"\"\"Randomize robot dynamics\"\"\" friction = np.random.uniform( self.randomization_params['dynamics']['friction_range'][0], self.randomization_params['dynamics']['friction_range'][1] ) restitution = np.random.uniform( self.randomization_params['dynamics']['restitution_range'][0], self.randomization_params['dynamics']['restitution_range'][1] ) # Apply randomized dynamics properties pass"
 },
 {
  "chapter": "Week 8",
  "week": 8,
  "title": "NVIDIA Isaac Platform: AI-Powered Robotics",
  "heading": "Sim-to-Real Transfer Techniques",
  "url": "/docs/week8/nvidia-isaac-sim",
  "text": "= np.random.uniform( self.randomization_params['dynamics']['restitution_range'][0], self.randomization_params['dynamics']['restitution_range'][1] ) # Apply randomized dynamics properties pass class SystemIdentification: \"\"\"System identification for sim-to-real transfer\"\"\" def __init__(self): self.physical_params = {} self.simulation_params = {} def identify_physical_system(self, robot) -> Dict: \"\"\"Identify physical system parameters\"\"\" # Collect data from real robot # Estimate parameters like mass, friction, actuator dynamics params = { 'mass': self.estimate_mass(robot), 'friction_coefficients': self.estimate_friction(robot), 'inertia_tensor': self.estimate_inertia(robot), 'actuator_dynamics': self.estimate_actuator_dynamics(robot) } return params def estimate_mass(self, robot) -> float: \"\"\"Estimate robot mass through force/torque measurements. Example value below — measure it on your robot with force/torque sensors instead of using this number. \"\"\" return 10.0  # Example mass in kg def estimate_friction(self, robot) -> Dict: \"\"\"Estimate friction coefficients."
 },
 {
  "chapter": "Week 8",
  "week": 8,
  "title": "NVIDIA Isaac Platform: AI-Powered Robotics",
  "heading": "Sim-to-Real Transfer Techniques",
  "url": "/docs/week8/nvidia-isaac-sim",
  "text": "— measure it on your robot with force/torque sensors instead of using this number. \"\"\" return 10.0  # Example mass in kg def estimate_friction(self, robot) -> Dict: \"\"\"Estimate friction coefficients. Example values below — derive them from motion analysis on your robot instead of using these numbers. \"\"\" return { 'static': 0.5, 'dynamic': 0.4 } def estimate_inertia(self, robot) -> np.ndarray: \"\"\"Estimate inertia tensor. Example value below (identity = unit inertia) — derive it from rotational motion analysis on your robot instead. \"\"\" return np.eye(3)  # Example: unit inertia tensor def estimate_actuator_dynamics(self, robot) -> Dict: \"\"\"Estimate actuator dynamics (delay, saturation, etc.). Example values below — derive them from step-response analysis on your robot instead of using these numbers. \"\"\" return { 'delay': 0.02,  # seconds 'saturation': 10.0,  # Nm 'bandwidth': 10.0  # Hz } class AdaptationNetwork(nn.Module): \"\"\"Neural network for domain adaptation\"\"\" def __init__(self, input_dim: int, output_dim: int): super(AdaptationNetwork, self).__init__() self.encoder = nn.Sequential( nn.Linear(input_dim, 256), nn.ReLU(), nn.Linear(256, 128), nn.ReLU() )"
 },
 {
  "chapter": "Week 8",
  "week": 8,
  "title": "NVIDIA Isaac Platform: AI-Powered Robotics",
  "heading": "Sim-to-Real Transfer Techniques",
  "url": "/docs/week8/nvidia-isaac-sim",
  "text": "def __init__(self, input_dim: int, output_dim: int): super(AdaptationNetwork, self).__init__() self.encoder = nn.Sequential( nn.Linear(input_dim, 256), nn.ReLU(), nn.Linear(256, 128), nn.ReLU() ) self.sim_to_real = nn.Sequential( nn.Linear(128, 128), nn.ReLU(), nn.Linear(128, output_dim) ) self.real_to_sim = nn.Sequential( nn.Linear(128, 128), nn.ReLU(), nn.Linear(128, output_dim) ) def forward(self, x, direction='sim_to_real'): \"\"\"Adapt features between simulation and reality\"\"\" encoded = self.encoder(x) if direction == 'sim_to_real': return self.sim_to_real(encoded) elif direction == 'real_to_sim': return self.real_to_sim(encoded) else: raise ValueError(f\"Unknown direction: {direction}\") class SimToRealTransfer: \"\"\"Comprehensive sim-to-real transfer framework\"\"\" def __init__(self): self.domain_randomizer = DomainRandomization() self.system_identifier = SystemIdentification() self.adaptation_net = AdaptationNetwork(256, 256)  # Example dimensions # Training parameters self.adaptation_optimizer = torch.optim.Adam( self.adaptation_net.parameters(), lr=1e-4 )"
 },
 {
  "chapter": "Week 8",
  "week": 8,
  "title": "NVIDIA Isaac Platform: AI-Powered Robotics",
  "heading": "Sim-to-Real Transfer Techniques",
  "url": "/docs/week8/nvidia-isaac-sim",
  "text": "self.adaptation_net = AdaptationNetwork(256, 256)  # Example dimensions # Training parameters self.adaptation_optimizer = torch.optim.Adam( self.adaptation_net.parameters(), lr=1e-4 ) def calibrate_simulation(self, real_robot, sim_robot): \"\"\"Calibrate simulation to match real robot\"\"\" # Identify real robot parameters real_params = self.system_identifier.identify_physical_system(real_robot) # Adjust simulation parameters to match self.adjust_simulation_parameters(sim_robot, real_params) def adjust_simulation_parameters(self, sim_robot, real_params): \"\"\"Adjust simulation parameters based on real robot identification\"\"\" # Update mass sim_robot.set_mass(real_params['mass']) # Update friction sim_robot.set_friction_coefficients(real_params['friction_coefficients']) # Update inertia sim_robot.set_inertia_tensor(real_params['inertia_tensor']) # Update actuator dynamics sim_robot.set_actuator_dynamics(real_params['actuator_dynamics']) def train_adaptation_network(self, sim_data, real_data): \"\"\"Train adaptation network to bridge sim and real domains\"\"\" # Align data dimensions sim_features = self.extract_features(sim_data) real_features = self.extract_features(real_data)"
 },
 {
  "chapter": "Week 8",
  "week": 8,
  "title": "NVIDIA Isaac Platform: AI-Powered Robotics",
  "heading": "Sim-to-Real Transfer Techniques",
  "url": "/docs/week8/nvidia-isaac-sim",
  "text": "real_data): \"\"\"Train adaptation network to bridge sim and real domains\"\"\" # Align data dimensions sim_features = self.extract_features(sim_data) real_features = self.extract_features(real_data) # Train adaptation network for epoch in range(100):  # Example training loop # Forward pass: sim -> real adapted_sim = self.adaptation_net(sim_features, 'sim_to_real') # Compute loss (e.g., MSE between adapted sim and real) loss = torch.nn.functional.mse_loss(adapted_sim, real_features) # Backward pass self.adaptation_optimizer.zero_grad() loss.backward() self.adaptation_optimizer.step() def extract_features(self, data): \"\"\"Convert raw observations to a tensor for the adaptation network. This is the minimal version — it passes the raw values through. A fuller version would add visual features, proprioceptive features, or a learned encoder here. \"\"\" return torch.FloatTensor(data) def main(): \"\"\"Main function demonstrating sim-to-real techniques\"\"\" transfer_framework = SimToRealTransfer() # Example usage: # 1. Calibrate simulation to real robot # real_robot = connect_to_real_robot() # sim_robot = get_simulation_robot() # transfer_framework.calibrate_simulation(real_robot, sim_robot)"
 },
 {
  "chapter": "Week 8",
  "week": 8,
  "title": "NVIDIA Isaac Platform: AI-Powered Robotics",
  "heading": "Sim-to-Real Transfer Techniques",
  "url": "/docs/week8/nvidia-isaac-sim",
  "text": "# Example usage: # 1. Calibrate simulation to real robot # real_robot = connect_to_real_robot() # sim_robot = get_simulation_robot() # transfer_framework.calibrate_simulation(real_robot, sim_robot) # 2. Apply domain randomization during training # domain_randomizer = DomainRandomization() # for episode in range(num_episodes): #     domain_randomizer.randomize_lighting(scene) #     domain_randomizer.randomize_textures(objects) #     domain_randomizer.randomize_dynamics(robot) #     # Train in randomized environment # 3. Train adaptation network # sim_data = collect_simulation_data() # real_data = collect_real_data() # transfer_framework.train_adaptation_network(sim_data, real_data) print(\"Sim-to-real transfer framework initialized\") if __name__ == \"__main__\": main()"
 },
 {
  "chapter": "Week 8",
  "week": 8,
  "title": "NVIDIA Isaac Platform: AI-Powered Robotics",
  "heading": "Multi-Robot Simulation",
  "url": "/docs/week8/nvidia-isaac-sim",
  "text": "from omni.isaac.core import World from omni.isaac.core.robots import Robot from omni.isaac.core.utils.stage import add_reference_to_stage from omni.isaac.core.utils.nucleus import get_assets_root_path class MultiRobotSimulation: def __init__(self, num_robots: int = 4): self.num_robots = num_robots self.world = World(stage_units_in_meters=1.0) self.robots = [] # Initialize multi-robot environment self.setup_environment() def setup_environment(self): \"\"\"Setup environment with multiple robots\"\"\" # Add ground plane self.world.scene.add_default_ground_plane() # Add multiple robots with different starting positions for i in range(self.num_robots): # Calculate starting position in a circle angle = 2 * np.pi * i / self.num_robots x = 2 * np.cos(angle) y = 2 * np.sin(angle) # Add robot to simulation robot = self.world.scene.add( Robot( prim_path=f\"/World/Robot_{i}\", name=f\"robot_{i}\", usd_path=self.get_robot_usd_path(), position=[x, 0, y], orientation=[0, 0, 0, 1] ) ) self.robots.append(robot)"
 },
 {
  "chapter": "Week 8",
  "week": 8,
  "title": "NVIDIA Isaac Platform: AI-Powered Robotics",
  "heading": "Multi-Robot Simulation",
  "url": "/docs/week8/nvidia-isaac-sim",
  "text": "robot = self.world.scene.add( Robot( prim_path=f\"/World/Robot_{i}\", name=f\"robot_{i}\", usd_path=self.get_robot_usd_path(), position=[x, 0, y], orientation=[0, 0, 0, 1] ) ) self.robots.append(robot) def get_robot_usd_path(self) -> str: \"\"\"Get USD path for robot model\"\"\" assets_root_path = get_assets_root_path() if assets_root_path: return assets_root_path + \"/Isaac/Robots/Carter/carter_navigation.usd\" else: # Fallback to a simple robot model return \"/path/to/simple_robot.usd\" def run_multi_robot_scenario(self): \"\"\"Run a multi-robot scenario\"\"\" self.world.reset() for step in range(1000):  # Run for 1000 steps # Get robot states robot_states = [] for i, robot in enumerate(self.robots): position = robot.get_world_poses()[0][0] orientation = robot.get_world_poses()[1][0] robot_states.append((position, orientation)) # Compute actions for each robot (simple example: move in circle) actions = [] for i, (pos, orient) in enumerate(robot_states): # Simple circular motion target_angle = 2 * np.pi * step / 200 + 2 * np.pi * i / self.num_robots target_x = 2 * np.cos(target_angle) target_y = 2 * np.sin(target_angle) # Compute velocity towards target dx = target_x - pos[0] dy = target_y - pos[1]"
 },
 {
  "chapter": "Week 8",
  "week": 8,
  "title": "NVIDIA Isaac Platform: AI-Powered Robotics",
  "heading": "Multi-Robot Simulation",
  "url": "/docs/week8/nvidia-isaac-sim",
  "text": "* step / 200 + 2 * np.pi * i / self.num_robots target_x = 2 * np.cos(target_angle) target_y = 2 * np.sin(target_angle) # Compute velocity towards target dx = target_x - pos[0] dy = target_y - pos[1] linear_vel = min(np.sqrt(dx**2 + dy**2), 1.0)  # Max 1 m/s angular_vel = np.arctan2(dy, dx) - 0  # Simplified heading actions.append([linear_vel, angular_vel]) # Apply actions (this would involve more complex control in practice) for i, action in enumerate(actions): # In practice, this would send commands to each robot's controller pass # Step simulation self.world.step(render=True) def main(): # Create multi-robot simulation multi_sim = MultiRobotSimulation(num_robots=4) # Run scenario multi_sim.run_multi_robot_scenario() if __name__ == \"__main__\": main()"
 },
 {
  "chapter": "Week 8",
  "week": 8,
  "title": "NVIDIA Isaac Platform: AI-Powered Robotics",
  "heading": "Hands-on Exercise",
  "url": "/docs/week8/nvidia-isaac-sim",
  "text": "Implement a complete Isaac platform system: 1. Set up Isaac Sim with a robot model 2. Create a photorealistic environment 3. Implement Isaac ROS perception pipeline 4. Generate synthetic data for training 5. Apply reinforcement learning to train a navigation policy 6. Implement sim-to-real transfer techniques 7. Test the system with domain randomization"
 },
 {
  "chapter": "Week 8",
  "week": 8,
  "title": "NVIDIA Isaac Platform: AI-Powered Robotics",
  "heading": "Review Questions",
  "url": "/docs/week8/nvidia-isaac-sim",
  "text": "1. What are the key advantages of Isaac Sim over other simulation platforms? 2. How does Isaac ROS accelerate perception and navigation tasks? 3. What is the role of synthetic data generation in AI training? 4. How do sim-to-real transfer techniques help bridge simulation and reality?"
 },
 {
  "chapter": "Week 8",
  "week": 8,
  "title": "NVIDIA Isaac Platform: AI-Powered Robotics",
  "heading": "Check Your Understanding",
  "url": "/docs/week8/nvidia-isaac-sim",
  "text": "<Quiz quizId=\"isaac-platform\" questions={ISAAC_PLATFORM_QUIZZES['isaac-platform'].questions} />"
 },
 {
  "chapter": "Week 8",
  "week": 8,
  "title": "NVIDIA Isaac Platform: AI-Powered Robotics",
  "heading": "Further Reading",
  "url": "/docs/week8/nvidia-isaac-sim",
  "text": "- [NVIDIA Isaac Sim Documentation](https://docs.omniverse.nvidia.com/isaacsim/latest/index.html) - [Isaac ROS Documentation](https://nvidia-isaac-ros.github.io/v/release-2.1/index.html) - [Isaac Lab Documentation](https://isaac-sim.github.io/IsaacLab/) - \"Reinforcement Learning for Robotics\" by Gerkey and Matarić"
 },
 {
  "chapter": "Week 9",
  "week": 9,
  "title": "Isaac ROS: Hardware-Accelerated Perception and Navigation",
  "heading": "",
  "url": "/docs/week9/isaac-ros",
  "text": "This chapter focuses on Isaac ROS, NVIDIA's hardware-accelerated robotics software development kit that bridges the gap between perception and navigation with GPU acceleration for real-time performance."
 },
 {
  "chapter": "Week 9",
  "week": 9,
  "title": "Isaac ROS: Hardware-Accelerated Perception and Navigation",
  "heading": "Learning Objectives",
  "url": "/docs/week9/isaac-ros",
  "text": "By the end of this week, you will be able to: - Install and configure Isaac ROS packages - Implement hardware-accelerated perception pipelines - Use Isaac ROS for Visual SLAM (VSLAM) and navigation - Integrate Isaac ROS with Nav2 for path planning - Deploy Isaac ROS nodes for bipedal humanoid movement - Optimize perception pipelines for real-time performance"
 },
 {
  "chapter": "Week 9",
  "week": 9,
  "title": "Isaac ROS: Hardware-Accelerated Perception and Navigation",
  "heading": "Prerequisites",
  "url": "/docs/week9/isaac-ros",
  "text": "- Understanding of NVIDIA Isaac platform (Week 8) - Basic knowledge of ROS 2 concepts (Weeks 3-5) - Understanding of perception systems (Weeks 6-7) - Familiarity with GPU computing concepts"
 },
 {
  "chapter": "Week 9",
  "week": 9,
  "title": "Isaac ROS: Hardware-Accelerated Perception and Navigation",
  "heading": "Introduction to Isaac ROS",
  "url": "/docs/week9/isaac-ros",
  "text": "Isaac ROS is a collection of hardware-accelerated perception and navigation packages that leverage NVIDIA GPUs for real-time robotics applications. Key features include: - **Hardware Acceleration**: GPU-accelerated processing for perception tasks - **Real-time Performance**: Optimized for real-time robotics applications - **ROS 2 Integration**: Native ROS 2 support with standard interfaces - **Modular Architecture**: Reusable, composable nodes for various applications - **Industry Standard**: Used in commercial robotics applications"
 },
 {
  "chapter": "Week 9",
  "week": 9,
  "title": "Isaac ROS: Hardware-Accelerated Perception and Navigation",
  "heading": "Key Isaac ROS Packages",
  "url": "/docs/week9/isaac-ros",
  "text": "- **Isaac ROS Apriltag**: GPU-accelerated AprilTag detection - **Isaac ROS DNN Inference**: Hardware-accelerated neural network inference - **Isaac ROS Stereo Dense Reconstruction**: Depth estimation from stereo cameras - **Isaac ROS VSLAM**: Visual Simultaneous Localization and Mapping - **Isaac ROS Manipulators**: GPU-accelerated manipulation algorithms - **Isaac ROS Visual Perception**: General visual perception algorithms"
 },
 {
  "chapter": "Week 9",
  "week": 9,
  "title": "Isaac ROS: Hardware-Accelerated Perception and Navigation",
  "heading": "System Requirements",
  "url": "/docs/week9/isaac-ros",
  "text": "- NVIDIA GPU with Tensor Cores (RTX series recommended) - CUDA 11.8 or newer - Ubuntu 20.04 or 22.04 - ROS 2 Humble Hawksbill"
 },
 {
  "chapter": "Week 9",
  "week": 9,
  "title": "Isaac ROS: Hardware-Accelerated Perception and Navigation",
  "heading": "Installation Methods",
  "url": "/docs/week9/isaac-ros",
  "text": "#### Method 1: APT Package Installation curl -sL https://nvidia.github.io/nvidia-container-runtime/gpgkey | sudo apt-key add - curl -sL https://nvidia.github.io/nvidia-docker/gpgkey | sudo apt-key add - sudo apt update sudo apt install ros-humble-isaac-ros-all ros2 run isaac_ros_apriltag isaac_ros_apriltag_node #### Method 2: Docker Installation docker pull nvcr.io/nvidia/isaac-ros:latest docker run --gpus all -it --rm \\ --network=host \\ --env \"NVIDIA_VISIBLE_DEVICES=all\" \\ --env \"NVIDIA_DRIVER_CAPABILITIES=all\" \\ --volume /tmp/.X11-unix:/tmp/.X11-unix:rw \\ --env=\"DISPLAY\" \\ nvcr.io/nvidia/isaac-ros:latest"
 },
 {
  "chapter": "Week 9",
  "week": 9,
  "title": "Isaac ROS: Hardware-Accelerated Perception and Navigation",
  "heading": "Isaac ROS Apriltag Detection",
  "url": "/docs/week9/isaac-ros",
  "text": "AprilTag detection is crucial for precise localization and object tracking: from rclpy.node import Node from sensor_msgs.msg import Image, CameraInfo from geometry_msgs.msg import PoseStamped from vision_msgs.msg import AprilTagDetectionArray, AprilTagDetection from cv_bridge import CvBridge class IsaacApriltagNode(Node): def __init__(self): super().__init__('isaac_apriltag_node') # Initialize CV bridge self.cv_bridge = CvBridge() # Camera info storage self.camera_intrinsics = None self.camera_distortion = None # Publishers and subscribers self.image_sub = self.create_subscription( Image, '/camera/image_rect_color', self.image_callback, 10 ) self.camera_info_sub = self.create_subscription( CameraInfo, '/camera/camera_info', self.camera_info_callback, 10 ) self.detection_pub = self.create_publisher( AprilTagDetectionArray, '/isaac_ros/apriltag_detections', 10 ) # AprilTag detector parameters self.tag_family = 'tag36h11'  # AprilTag family self.tag_size = 0.16  # Tag size in meters (16 cm) # AprilTag detector (using GPU acceleration in Isaac ROS) self.detector = self.initialize_apriltag_detector()"
 },
 {
  "chapter": "Week 9",
  "week": 9,
  "title": "Isaac ROS: Hardware-Accelerated Perception and Navigation",
  "heading": "Isaac ROS Apriltag Detection",
  "url": "/docs/week9/isaac-ros",
  "text": "= 'tag36h11'  # AprilTag family self.tag_size = 0.16  # Tag size in meters (16 cm) # AprilTag detector (using GPU acceleration in Isaac ROS) self.detector = self.initialize_apriltag_detector() def initialize_apriltag_detector(self): \"\"\"Initialize GPU-accelerated AprilTag detector\"\"\" try: detector = apriltag.Detector(families=self.tag_family) self.get_logger().info('AprilTag detector initialized') return detector except ImportError: self.get_logger().error('AprilTag detector not available') return None def camera_info_callback(self, msg): \"\"\"Process camera calibration information\"\"\" self.camera_intrinsics = np.array(msg.k).reshape(3, 3) self.camera_distortion = np.array(msg.d) def image_callback(self, msg): \"\"\"Process image for AprilTag detection\"\"\" if self.detector is None: return if self.camera_intrinsics is None or self.camera_distortion is None: self.get_logger().warn('Camera calibration not received yet') return try: # Convert ROS image to OpenCV format cv_image = self.cv_bridge.imgmsg_to_cv2(msg, \"bgr8\")"
 },
 {
  "chapter": "Week 9",
  "week": 9,
  "title": "Isaac ROS: Hardware-Accelerated Perception and Navigation",
  "heading": "Isaac ROS Apriltag Detection",
  "url": "/docs/week9/isaac-ros",
  "text": "or self.camera_distortion is None: self.get_logger().warn('Camera calibration not received yet') return try: # Convert ROS image to OpenCV format cv_image = self.cv_bridge.imgmsg_to_cv2(msg, \"bgr8\") # Detect AprilTags gray_image = cv2.cvtColor(cv_image, cv2.COLOR_BGR2GRAY) detections = self.detector.detect( gray_image, estimate_tag_pose=True, camera_params=(self.camera_intrinsics[0, 0], self.camera_intrinsics[1, 1], self.camera_intrinsics[0, 2], self.camera_intrinsics[1, 2]), tag_size=self.tag_size ) # Create and publish detections detection_array = AprilTagDetectionArray() detection_array.header = msg.header for detection in detections: apriltag_detection = AprilTagDetection() # Tag ID apriltag_detection.id = [int(detection.tag_id)] # Pose estimation if detection.pose is not None: pose = PoseStamped() pose.header = msg.header pose.pose.position.x = detection.pose[0][3] pose.pose.position.y = detection.pose[1][3] pose.pose.position.z = detection.pose[2][3]"
 },
 {
  "chapter": "Week 9",
  "week": 9,
  "title": "Isaac ROS: Hardware-Accelerated Perception and Navigation",
  "heading": "Isaac ROS Apriltag Detection",
  "url": "/docs/week9/isaac-ros",
  "text": "is not None: pose = PoseStamped() pose.header = msg.header pose.pose.position.x = detection.pose[0][3] pose.pose.position.y = detection.pose[1][3] pose.pose.position.z = detection.pose[2][3] # Convert rotation matrix to quaternion R = detection.pose[:3, :3] qw, qx, qy, qz = self.rotation_matrix_to_quaternion(R) pose.pose.orientation.w = qw pose.pose.orientation.x = qx pose.pose.orientation.y = qy pose.pose.orientation.z = qz apriltag_detection.pose = pose detection_array.detections.append(apriltag_detection) # Publish detections self.detection_pub.publish(detection_array) # Log detection results self.get_logger().info(f'Detected {len(detections)} AprilTags') except Exception as e: self.get_logger().error(f'Error processing AprilTag detection: {e}')"
 },
 {
  "chapter": "Week 9",
  "week": 9,
  "title": "Isaac ROS: Hardware-Accelerated Perception and Navigation",
  "heading": "Isaac ROS Apriltag Detection",
  "url": "/docs/week9/isaac-ros",
  "text": "# Log detection results self.get_logger().info(f'Detected {len(detections)} AprilTags') except Exception as e: self.get_logger().error(f'Error processing AprilTag detection: {e}') def rotation_matrix_to_quaternion(self, R): \"\"\"Convert rotation matrix to quaternion\"\"\" trace = np.trace(R) if trace > 0: s = np.sqrt(trace + 1.0) * 2  # s = 4 * qw qw = 0.25 * s qx = (R[2, 1] - R[1, 2]) / s qy = (R[0, 2] - R[2, 0]) / s qz = (R[1, 0] - R[0, 1]) / s else: if R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]: s = np.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2  # s = 4 * qx qw = (R[2, 1] - R[1, 2]) / s qx = 0.25 * s qy = (R[0, 1] + R[1, 0]) / s qz = (R[0, 2] + R[2, 0]) / s elif R[1, 1] > R[2, 2]: s = np.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2  # s = 4 * qy qw = (R[0, 2] - R[2, 0]) / s qx = (R[0, 1] + R[1, 0]) / s qy = 0.25 * s qz = (R[1, 2] + R[2, 1]) / s else: s = np.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2  # s = 4 * qz qw = (R[1, 0] - R[0, 1]) / s qx = (R[0, 2] + R[2, 0]) / s qy = (R[1, 2] + R[2, 1]) / s qz = 0.25 * s return qw, qx, qy, qz def main(): rclpy.init() apriltag_node = IsaacApriltagNode()"
 },
 {
  "chapter": "Week 9",
  "week": 9,
  "title": "Isaac ROS: Hardware-Accelerated Perception and Navigation",
  "heading": "Isaac ROS Apriltag Detection",
  "url": "/docs/week9/isaac-ros",
  "text": "2  # s = 4 * qz qw = (R[1, 0] - R[0, 1]) / s qx = (R[0, 2] + R[2, 0]) / s qy = (R[1, 2] + R[2, 1]) / s qz = 0.25 * s return qw, qx, qy, qz def main(): rclpy.init() apriltag_node = IsaacApriltagNode() try: rclpy.spin(apriltag_node) except KeyboardInterrupt: apriltag_node.get_logger().info('Shutting down AprilTag node') finally: apriltag_node.destroy_node() rclpy.shutdown() if __name__ == '__main__': main()"
 },
 {
  "chapter": "Week 9",
  "week": 9,
  "title": "Isaac ROS: Hardware-Accelerated Perception and Navigation",
  "heading": "Isaac ROS DNN Inference",
  "url": "/docs/week9/isaac-ros",
  "text": "Hardware-accelerated neural network inference for real-time perception: from rclpy.node import Node from sensor_msgs.msg import Image from vision_msgs.msg import Detection2DArray, Detection2D, ObjectHypothesisWithPose from cv_bridge import CvBridge class IsaacDNNNode(Node): def __init__(self): super().__init__('isaac_dnn_node') # Initialize CV bridge self.cv_bridge = CvBridge() # Publishers and subscribers self.image_sub = self.create_subscription( Image, '/camera/image_rect_color', self.image_callback, 10 ) self.detection_pub = self.create_publisher( Detection2DArray, '/isaac_ros/dnn_detections', 10 ) # Path to a compiled TensorRT engine file (build one from your # model first, e.g. with `trtexec --onnx=model.onnx --saveEngine=model.engine`) self.engine_path = '/path/to/model.engine' self.tensorrt_engine = self.load_tensorrt_model() self.input_width = 640 self.input_height = 480 # Detection confidence threshold self.confidence_threshold = 0.5 def load_tensorrt_model(self): \"\"\"Load a compiled TensorRT engine file for inference.\"\"\" try:"
 },
 {
  "chapter": "Week 9",
  "week": 9,
  "title": "Isaac ROS: Hardware-Accelerated Perception and Navigation",
  "heading": "Isaac ROS DNN Inference",
  "url": "/docs/week9/isaac-ros",
  "text": "= 640 self.input_height = 480 # Detection confidence threshold self.confidence_threshold = 0.5 def load_tensorrt_model(self): \"\"\"Load a compiled TensorRT engine file for inference.\"\"\" try: runtime = trt.Runtime(trt.Logger(trt.Logger.WARNING)) with open(self.engine_path, 'rb') as f: engine = runtime.deserialize_cuda_engine(f.read()) self.get_logger().info('TensorRT model loaded') return engine except ImportError: self.get_logger().error('TensorRT not available') return None except FileNotFoundError: self.get_logger().error(f'TensorRT engine file not found: {self.engine_path}') return None def image_callback(self, msg): \"\"\"Process image through DNN for object detection\"\"\" if self.tensorrt_engine is None: return try: # Convert ROS image to OpenCV format cv_image = self.cv_bridge.imgmsg_to_cv2(msg, \"bgr8\") # Preprocess image for DNN processed_image = self.preprocess_image(cv_image) # Run inference (this would use TensorRT in Isaac ROS) detections = self.run_inference(processed_image) # Create and publish detection results detection_array = Detection2DArray() detection_array.header = msg.header"
 },
 {
  "chapter": "Week 9",
  "week": 9,
  "title": "Isaac ROS: Hardware-Accelerated Perception and Navigation",
  "heading": "Isaac ROS DNN Inference",
  "url": "/docs/week9/isaac-ros",
  "text": "(this would use TensorRT in Isaac ROS) detections = self.run_inference(processed_image) # Create and publish detection results detection_array = Detection2DArray() detection_array.header = msg.header for detection in detections: if detection['confidence'] > self.confidence_threshold: det_msg = Detection2D() det_msg.header = msg.header # Bounding box bbox = detection['bbox'] det_msg.bbox.size_x = bbox['width'] det_msg.bbox.size_y = bbox['height'] # Center position center_x = bbox['x'] + bbox['width'] / 2 center_y = bbox['y'] + bbox['height'] / 2 det_msg.bbox.center.x = center_x det_msg.bbox.center.y = center_y # Classification hypothesis hypothesis = ObjectHypothesisWithPose() hypothesis.hypothesis.class_id = detection['class_id'] hypothesis.hypothesis.score = detection['confidence'] det_msg.results.append(hypothesis) detection_array.detections.append(det_msg) # Publish detections self.detection_pub.publish(detection_array) # Log detection results self.get_logger().info(f'Published {len(detection_array.detections)} detections') except Exception as e: self.get_logger().error(f'Error processing DNN inference: {e}')"
 },
 {
  "chapter": "Week 9",
  "week": 9,
  "title": "Isaac ROS: Hardware-Accelerated Perception and Navigation",
  "heading": "Isaac ROS DNN Inference",
  "url": "/docs/week9/isaac-ros",
  "text": "# Log detection results self.get_logger().info(f'Published {len(detection_array.detections)} detections') except Exception as e: self.get_logger().error(f'Error processing DNN inference: {e}') def preprocess_image(self, image): \"\"\"Preprocess image for DNN inference\"\"\" # Resize image to model input size resized = cv2.resize(image, (self.input_width, self.input_height)) # Normalize pixel values normalized = resized.astype(np.float32) / 255.0 # Convert to channel-first format (CHW) chw_image = np.transpose(normalized, (2, 0, 1)) return chw_image def run_inference(self, image): \"\"\"Run inference using TensorRT (simulated)\"\"\" # In Isaac ROS, this would run inference on the GPU using TensorRT # For demonstration, we'll simulate detection results # In practice, this would use Isaac ROS DNN nodes # Simulate detection results detections = [ { 'bbox': {'x': 100, 'y': 100, 'width': 50, 'height': 50}, 'class_id': 'person', 'confidence': 0.85 }, { 'bbox': {'x': 200, 'y': 150, 'width': 40, 'height': 60}, 'class_id': 'chair', 'confidence': 0.78 } ] return detections def main(): rclpy.init() dnn_node = IsaacDNNNode()"
 },
 {
  "chapter": "Week 9",
  "week": 9,
  "title": "Isaac ROS: Hardware-Accelerated Perception and Navigation",
  "heading": "Isaac ROS DNN Inference",
  "url": "/docs/week9/isaac-ros",
  "text": "'confidence': 0.85 }, { 'bbox': {'x': 200, 'y': 150, 'width': 40, 'height': 60}, 'class_id': 'chair', 'confidence': 0.78 } ] return detections def main(): rclpy.init() dnn_node = IsaacDNNNode() try: rclpy.spin(dnn_node) except KeyboardInterrupt: dnn_node.get_logger().info('Shutting down DNN node') finally: dnn_node.destroy_node() rclpy.shutdown() if __name__ == '__main__': main()"
 },
 {
  "chapter": "Week 9",
  "week": 9,
  "title": "Isaac ROS: Hardware-Accelerated Perception and Navigation",
  "heading": "Isaac ROS VSLAM (Visual SLAM)",
  "url": "/docs/week9/isaac-ros",
  "text": "Visual SLAM for localization and mapping: from rclpy.node import Node from sensor_msgs.msg import Image, Imu from geometry_msgs.msg import PoseStamped from nav_msgs.msg import Odometry from sensor_msgs.msg import PointCloud2 from std_msgs.msg import Header from cv_bridge import CvBridge class IsaacVSLAMNode(Node): def __init__(self): super().__init__('isaac_vslam_node') # Initialize CV bridge self.cv_bridge = CvBridge() # Camera parameters (these would come from camera info in practice) self.fx = 554.25  # Focal length x self.fy = 554.25  # Focal length y self.cx = 320.5   # Principal point x self.cy = 240.5   # Principal point y # Feature tracking self.feature_detector = cv2.SIFT_create() self.matcher = cv2.BFMatcher() self.prev_keypoints = None self.prev_descriptors = None self.prev_image = None # Pose estimation self.current_pose = np.eye(4)  # 4x4 transformation matrix self.keyframes = []  # Store key poses"
 },
 {
  "chapter": "Week 9",
  "week": 9,
  "title": "Isaac ROS: Hardware-Accelerated Perception and Navigation",
  "heading": "Isaac ROS VSLAM (Visual SLAM)",
  "url": "/docs/week9/isaac-ros",
  "text": "self.prev_keypoints = None self.prev_descriptors = None self.prev_image = None # Pose estimation self.current_pose = np.eye(4)  # 4x4 transformation matrix self.keyframes = []  # Store key poses # Publishers and subscribers self.left_image_sub = self.create_subscription( Image, '/stereo_camera/left/image_rect_color', self.left_image_callback, 10 ) self.right_image_sub = self.create_subscription( Image, '/stereo_camera/right/image_rect_color', self.right_image_callback, 10 ) self.imu_sub = self.create_subscription( Imu, '/imu/data', self.imu_callback, 10 ) self.pose_pub = self.create_publisher(PoseStamped, '/vslam/pose', 10) self.odom_pub = self.create_publisher(Odometry, '/vslam/odometry', 10) self.map_pub = self.create_publisher(PointCloud2, '/vslam/map', 10) # Processing parameters self.min_matches = 10 self.keyframe_threshold = 0.1  # Movement threshold for keyframes def left_image_callback(self, msg): \"\"\"Process left camera image for VSLAM\"\"\" try: # Convert ROS image to OpenCV format cv_image = self.cv_bridge.imgmsg_to_cv2(msg, \"bgr8\") # Process VSLAM self.process_vslam(cv_image, msg.header) except Exception as e: self.get_logger().error(f'Error processing VSLAM: {e}')"
 },
 {
  "chapter": "Week 9",
  "week": 9,
  "title": "Isaac ROS: Hardware-Accelerated Perception and Navigation",
  "heading": "Isaac ROS VSLAM (Visual SLAM)",
  "url": "/docs/week9/isaac-ros",
  "text": "format cv_image = self.cv_bridge.imgmsg_to_cv2(msg, \"bgr8\") # Process VSLAM self.process_vslam(cv_image, msg.header) except Exception as e: self.get_logger().error(f'Error processing VSLAM: {e}') def right_image_callback(self, msg): \"\"\"Process right camera image for stereo depth estimation\"\"\" # In Isaac ROS, this would be used for stereo depth estimation pass def imu_callback(self, msg): \"\"\"Process IMU data for sensor fusion\"\"\" # In Isaac ROS, IMU data would be fused with visual data # for more robust pose estimation pass def process_vslam(self, current_image, header): \"\"\"Process visual SLAM pipeline\"\"\" if self.prev_image is None: # Initialize first frame self.prev_image = current_image self.prev_keypoints, self.prev_descriptors = self.detect_features(current_image) return # Detect features in current frame curr_keypoints, curr_descriptors = self.detect_features(current_image) if curr_descriptors is None or self.prev_descriptors is None: self.prev_image = current_image self.prev_keypoints = curr_keypoints self.prev_descriptors = curr_descriptors return # Match features between frames matches = self.match_features(self.prev_descriptors, curr_descriptors)"
 },
 {
  "chapter": "Week 9",
  "week": 9,
  "title": "Isaac ROS: Hardware-Accelerated Perception and Navigation",
  "heading": "Isaac ROS VSLAM (Visual SLAM)",
  "url": "/docs/week9/isaac-ros",
  "text": "self.prev_keypoints = curr_keypoints self.prev_descriptors = curr_descriptors return # Match features between frames matches = self.match_features(self.prev_descriptors, curr_descriptors) if len(matches) < self.min_matches: self.get_logger().warn(f'Not enough matches: {len(matches)} < {self.min_matches}') self.prev_image = current_image self.prev_keypoints = curr_keypoints self.prev_descriptors = curr_descriptors return # Extract matched keypoints prev_pts = np.float32([self.prev_keypoints[m.queryIdx].pt for m in matches]).reshape(-1, 1, 2) curr_pts = np.float32([curr_keypoints[m.trainIdx].pt for m in matches]).reshape(-1, 1, 2) # Estimate motion using essential matrix E, mask = cv2.findEssentialMat( curr_pts, prev_pts, focal=self.fx, pp=(self.cx, self.cy), method=cv2.RANSAC, prob=0.999, threshold=1.0 ) if E is not None: # Recover pose from essential matrix _, R, t, _ = cv2.recoverPose(E, curr_pts, prev_pts, focal=self.fx, pp=(self.cx, self.cy)) # Create transformation matrix transformation = np.eye(4) transformation[:3, :3] = R transformation[:3, 3] = t.flatten() # Update current pose self.current_pose = self.current_pose @ np.linalg.inv(transformation)"
 },
 {
  "chapter": "Week 9",
  "week": 9,
  "title": "Isaac ROS: Hardware-Accelerated Perception and Navigation",
  "heading": "Isaac ROS VSLAM (Visual SLAM)",
  "url": "/docs/week9/isaac-ros",
  "text": "matrix transformation = np.eye(4) transformation[:3, :3] = R transformation[:3, 3] = t.flatten() # Update current pose self.current_pose = self.current_pose @ np.linalg.inv(transformation) # Publish pose self.publish_pose(header) # Check if we should create a keyframe translation_norm = np.linalg.norm(t) if translation_norm > self.keyframe_threshold: self.keyframes.append(self.current_pose.copy()) # Update previous frame data self.prev_image = current_image self.prev_keypoints = curr_keypoints self.prev_descriptors = curr_descriptors def detect_features(self, image): \"\"\"Detect features using SIFT (in practice, Isaac ROS uses optimized GPU algorithms)\"\"\" gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY) keypoints, descriptors = self.feature_detector.detectAndCompute(gray, None) return keypoints, descriptors def match_features(self, desc1, desc2): \"\"\"Match features between two descriptor sets\"\"\" if desc1 is None or desc2 is None: return [] matches = self.matcher.knnMatch(desc1, desc2, k=2) # Apply Lowe's ratio test good_matches = [] for match_pair in matches: if len(match_pair) == 2: m, n = match_pair if m.distance < 0.7 * n.distance: good_matches.append(m) return good_matches"
 },
 {
  "chapter": "Week 9",
  "week": 9,
  "title": "Isaac ROS: Hardware-Accelerated Perception and Navigation",
  "heading": "Isaac ROS VSLAM (Visual SLAM)",
  "url": "/docs/week9/isaac-ros",
  "text": "k=2) # Apply Lowe's ratio test good_matches = [] for match_pair in matches: if len(match_pair) == 2: m, n = match_pair if m.distance < 0.7 * n.distance: good_matches.append(m) return good_matches def publish_pose(self, header): \"\"\"Publish current estimated pose\"\"\" pose_msg = PoseStamped() pose_msg.header = header # Extract position and orientation from transformation matrix position = self.current_pose[:3, 3] pose_msg.pose.position.x = float(position[0]) pose_msg.pose.position.y = float(position[1]) pose_msg.pose.position.z = float(position[2]) # Convert rotation matrix to quaternion R = self.current_pose[:3, :3] qw, qx, qy, qz = self.rotation_matrix_to_quaternion(R) pose_msg.pose.orientation.w = qw pose_msg.pose.orientation.x = qx pose_msg.pose.orientation.y = qy pose_msg.pose.orientation.z = qz self.pose_pub.publish(pose_msg) # Also publish as odometry odom_msg = Odometry() odom_msg.header = header odom_msg.pose.pose = pose_msg.pose self.odom_pub.publish(odom_msg)"
 },
 {
  "chapter": "Week 9",
  "week": 9,
  "title": "Isaac ROS: Hardware-Accelerated Perception and Navigation",
  "heading": "Isaac ROS VSLAM (Visual SLAM)",
  "url": "/docs/week9/isaac-ros",
  "text": "= qz self.pose_pub.publish(pose_msg) # Also publish as odometry odom_msg = Odometry() odom_msg.header = header odom_msg.pose.pose = pose_msg.pose self.odom_pub.publish(odom_msg) def rotation_matrix_to_quaternion(self, R): \"\"\"Convert rotation matrix to quaternion\"\"\" # Same implementation as in Apriltag node trace = np.trace(R) if trace > 0: s = np.sqrt(trace + 1.0) * 2 qw = 0.25 * s qx = (R[2, 1] - R[1, 2]) / s qy = (R[0, 2] - R[2, 0]) / s qz = (R[1, 0] - R[0, 1]) / s else: if R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]: s = np.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2 qw = (R[2, 1] - R[1, 2]) / s qx = 0.25 * s qy = (R[0, 1] + R[1, 0]) / s qz = (R[0, 2] + R[2, 0]) / s elif R[1, 1] > R[2, 2]: s = np.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2 qw = (R[0, 2] - R[2, 0]) / s qx = (R[0, 1] + R[1, 0]) / s qy = 0.25 * s qz = (R[1, 2] + R[2, 1]) / s else: s = np.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2 qw = (R[1, 0] - R[0, 1]) / s qx = (R[0, 2] + R[2, 0]) / s qy = (R[1, 2] + R[2, 1]) / s qz = 0.25 * s return qw, qx, qy, qz def main(): rclpy.init() vslam_node = IsaacVSLAMNode()"
 },
 {
  "chapter": "Week 9",
  "week": 9,
  "title": "Isaac ROS: Hardware-Accelerated Perception and Navigation",
  "heading": "Isaac ROS VSLAM (Visual SLAM)",
  "url": "/docs/week9/isaac-ros",
  "text": "0] - R[1, 1]) * 2 qw = (R[1, 0] - R[0, 1]) / s qx = (R[0, 2] + R[2, 0]) / s qy = (R[1, 2] + R[2, 1]) / s qz = 0.25 * s return qw, qx, qy, qz def main(): rclpy.init() vslam_node = IsaacVSLAMNode() try: rclpy.spin(vslam_node) except KeyboardInterrupt: vslam_node.get_logger().info('Shutting down VSLAM node') finally: vslam_node.destroy_node() rclpy.shutdown() if __name__ == '__main__': main()"
 },
 {
  "chapter": "Week 9",
  "week": 9,
  "title": "Isaac ROS: Hardware-Accelerated Perception and Navigation",
  "heading": "Isaac ROS Navigation with Nav2",
  "url": "/docs/week9/isaac-ros",
  "text": "Integration with Nav2 for path planning and navigation: from rclpy.node import Node from geometry_msgs.msg import PoseStamped, Twist from nav_msgs.msg import OccupancyGrid, Odometry from sensor_msgs.msg import LaserScan from nav2_msgs.action import NavigateToPose from rclpy.action import ActionClient from tf2_ros import TransformException from tf2_ros.buffer import Buffer from tf2_ros.transform_listener import TransformListener class IsaacNav2Bridge(Node): def __init__(self): super().__init__('isaac_nav2_bridge') # TF2 for coordinate transformations self.tf_buffer = Buffer() self.tf_listener = TransformListener(self.tf_buffer, self) # Action client for navigation self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose') # Subscribers for sensor data self.odom_sub = self.create_subscription( Odometry, '/odom', self.odom_callback, 10 ) self.scan_sub = self.create_subscription( LaserScan, '/scan', self.scan_callback, 10 ) self.map_sub = self.create_subscription( OccupancyGrid, '/map', self.map_callback, 10 ) # Publisher for velocity commands self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)"
 },
 {
  "chapter": "Week 9",
  "week": 9,
  "title": "Isaac ROS: Hardware-Accelerated Perception and Navigation",
  "heading": "Isaac ROS Navigation with Nav2",
  "url": "/docs/week9/isaac-ros",
  "text": "10 ) self.map_sub = self.create_subscription( OccupancyGrid, '/map', self.map_callback, 10 ) # Publisher for velocity commands self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10) # Robot state self.current_pose = None self.current_twist = None self.map_data = None # Navigation parameters self.linear_speed = 0.5  # m/s self.angular_speed = 0.5  # rad/s self.safety_distance = 0.5  # meters # Timer for processing self.nav_timer = self.create_timer(0.1, self.navigation_loop) def odom_callback(self, msg): \"\"\"Update robot pose from odometry\"\"\" self.current_pose = msg.pose.pose self.current_twist = msg.twist.twist def scan_callback(self, msg): \"\"\"Process laser scan for obstacle detection\"\"\" # Check for obstacles in front of robot front_scan = msg.ranges[len(msg.ranges)//2 - 5:len(msg.ranges)//2 + 5] min_distance = min(front_scan) if front_scan else float('inf') if min_distance < self.safety_distance: self.get_logger().warn(f'Obstacle detected at {min_distance:.2f}m, slowing down') def map_callback(self, msg): \"\"\"Update occupancy grid map\"\"\" self.map_data = msg def navigation_loop(self): \"\"\"Main navigation processing loop\"\"\" if self.current_pose is None: return"
 },
 {
  "chapter": "Week 9",
  "week": 9,
  "title": "Isaac ROS: Hardware-Accelerated Perception and Navigation",
  "heading": "Isaac ROS Navigation with Nav2",
  "url": "/docs/week9/isaac-ros",
  "text": "slowing down') def map_callback(self, msg): \"\"\"Update occupancy grid map\"\"\" self.map_data = msg def navigation_loop(self): \"\"\"Main navigation processing loop\"\"\" if self.current_pose is None: return # In Isaac ROS, this would interface with hardware-accelerated navigation # For example, using Isaac ROS' path planning algorithms pass def send_navigation_goal(self, x, y, theta=0.0): \"\"\"Send navigation goal to Nav2\"\"\" if not self.nav_client.wait_for_server(timeout_sec=1.0): self.get_logger().error('Navigation action server not available') return goal_msg = NavigateToPose.Goal() goal_msg.pose.header.frame_id = 'map' goal_msg.pose.pose.position.x = x goal_msg.pose.pose.position.y = y goal_msg.pose.pose.position.z = 0.0 # Convert theta to quaternion from math import sin, cos s = sin(theta / 2) c = cos(theta / 2) goal_msg.pose.pose.orientation.x = 0.0 goal_msg.pose.pose.orientation.y = 0.0 goal_msg.pose.pose.orientation.z = s goal_msg.pose.pose.orientation.w = c self.get_logger().info(f'Sending navigation goal: ({x}, {y}, {theta})') future = self.nav_client.send_goal_async(goal_msg) future.add_done_callback(self.navigation_result_callback)"
 },
 {
  "chapter": "Week 9",
  "week": 9,
  "title": "Isaac ROS: Hardware-Accelerated Perception and Navigation",
  "heading": "Isaac ROS Navigation with Nav2",
  "url": "/docs/week9/isaac-ros",
  "text": "= c self.get_logger().info(f'Sending navigation goal: ({x}, {y}, {theta})') future = self.nav_client.send_goal_async(goal_msg) future.add_done_callback(self.navigation_result_callback) def navigation_result_callback(self, future): \"\"\"Handle navigation result\"\"\" result = future.result() if result: self.get_logger().info('Navigation goal completed') else: self.get_logger().error('Navigation goal failed') def compute_velocity_command(self, target_pose): \"\"\"Compute velocity command to reach target pose\"\"\" if self.current_pose is None: return None # Calculate distance to target dx = target_pose.position.x - self.current_pose.position.x dy = target_pose.position.y - self.current_pose.position.y distance = np.sqrt(dx**2 + dy**2) # Calculate angle to target target_angle = np.arctan2(dy, dx) # Get current orientation (simplified - assumes z-axis rotation) current_yaw = self.quaternion_to_yaw(self.current_pose.orientation) # Compute angular error angle_error = target_angle - current_yaw # Normalize angle to [-pi, pi] while angle_error > np.pi: angle_error -= 2 * np.pi while angle_error < -np.pi: angle_error += 2 * np.pi"
 },
 {
  "chapter": "Week 9",
  "week": 9,
  "title": "Isaac ROS: Hardware-Accelerated Perception and Navigation",
  "heading": "Isaac ROS Navigation with Nav2",
  "url": "/docs/week9/isaac-ros",
  "text": "Compute angular error angle_error = target_angle - current_yaw # Normalize angle to [-pi, pi] while angle_error > np.pi: angle_error -= 2 * np.pi while angle_error < -np.pi: angle_error += 2 * np.pi # Create velocity command cmd_vel = Twist() if distance > 0.1:  # If not close to target cmd_vel.linear.x = min(self.linear_speed, distance * 0.5)  # Scale with distance cmd_vel.angular.z = max(-self.angular_speed, min(self.angular_speed, angle_error * 1.0)) else: cmd_vel.linear.x = 0.0 cmd_vel.angular.z = 0.0 return cmd_vel def quaternion_to_yaw(self, quaternion): \"\"\"Convert quaternion to yaw angle\"\"\" siny_cosp = 2 * (quaternion.w * quaternion.z + quaternion.x * quaternion.y) cosy_cosp = 1 - 2 * (quaternion.y * quaternion.y + quaternion.z * quaternion.z) return np.arctan2(siny_cosp, cosy_cosp) def main(): rclpy.init() nav_bridge = IsaacNav2Bridge() try: # Example: Send a navigation goal # nav_bridge.send_navigation_goal(1.0, 1.0, 0.0) rclpy.spin(nav_bridge) except KeyboardInterrupt: nav_bridge.get_logger().info('Shutting down Isaac Nav2 bridge') finally: nav_bridge.destroy_node() rclpy.shutdown() if __name__ == '__main__': main()"
 },
 {
  "chapter": "Week 9",
  "week": 9,
  "title": "Isaac ROS: Hardware-Accelerated Perception and Navigation",
  "heading": "Isaac ROS for Bipedal Humanoid Movement",
  "url": "/docs/week9/isaac-ros",
  "text": "Special considerations for humanoid robot navigation: from rclpy.node import Node from geometry_msgs.msg import PoseStamped, Twist from sensor_msgs.msg import JointState from std_msgs.msg import Float64MultiArray from builtin_interfaces.msg import Duration class IsaacHumanoidNavigation(Node): def __init__(self): super().__init__('isaac_humanoid_nav') # Publishers for humanoid-specific control self.joint_cmd_pub = self.create_publisher(JointState, '/joint_commands', 10) self.footstep_pub = self.create_publisher(Float64MultiArray, '/footsteps', 10) self.balance_pub = self.create_publisher(Float64MultiArray, '/balance_control', 10) # Subscribers self.odom_sub = self.create_subscription( PoseStamped, '/humanoid/pose', self.pose_callback, 10 ) self.imu_sub = self.create_subscription( Imu, '/imu/data', self.imu_callback, 10 ) self.joint_state_sub = self.create_subscription( JointState, '/joint_states', self.joint_state_callback, 10 ) # Humanoid-specific parameters self.leg_length = 0.8  # meters self.step_height = 0.1  # meters self.step_length = 0.3  # meters self.walk_frequency = 1.0  # Hz"
 },
 {
  "chapter": "Week 9",
  "week": 9,
  "title": "Isaac ROS: Hardware-Accelerated Perception and Navigation",
  "heading": "Isaac ROS for Bipedal Humanoid Movement",
  "url": "/docs/week9/isaac-ros",
  "text": "self.joint_state_callback, 10 ) # Humanoid-specific parameters self.leg_length = 0.8  # meters self.step_height = 0.1  # meters self.step_length = 0.3  # meters self.walk_frequency = 1.0  # Hz # Balance control parameters self.com_height = 0.8  # Center of mass height self.zmp_margin = 0.05  # Zero Moment Point safety margin # State tracking self.current_pose = None self.imu_data = None self.joint_states = None self.desired_footsteps = [] # Timer for humanoid control self.control_timer = self.create_timer(0.01, self.humanoid_control_loop) def pose_callback(self, msg): \"\"\"Update humanoid pose\"\"\" self.current_pose = msg.pose def imu_callback(self, msg): \"\"\"Update IMU data for balance control\"\"\" self.imu_data = msg def joint_state_callback(self, msg): \"\"\"Update joint states\"\"\" self.joint_states = msg def humanoid_control_loop(self): \"\"\"Main humanoid navigation control loop\"\"\" if self.current_pose is None or self.imu_data is None: return # Implement humanoid-specific navigation # This includes: # 1. Footstep planning for bipedal locomotion # 2. Balance control using ZMP (Zero Moment Point) # 3. Whole-body motion control # 4. Dynamic walking patterns"
 },
 {
  "chapter": "Week 9",
  "week": 9,
  "title": "Isaac ROS: Hardware-Accelerated Perception and Navigation",
  "heading": "Isaac ROS for Bipedal Humanoid Movement",
  "url": "/docs/week9/isaac-ros",
  "text": "navigation # This includes: # 1. Footstep planning for bipedal locomotion # 2. Balance control using ZMP (Zero Moment Point) # 3. Whole-body motion control # 4. Dynamic walking patterns # Example: Simple bipedal walking pattern self.execute_bipedal_walk() def plan_footsteps(self, target_pose): \"\"\"Plan footsteps for bipedal locomotion\"\"\" if self.current_pose is None: return [] # Calculate path to target dx = target_pose.position.x - self.current_pose.position.x dy = target_pose.position.y - self.current_pose.position.y distance = np.sqrt(dx**2 + dy**2) # Calculate number of steps needed num_steps = int(distance / self.step_length) + 1 footsteps = [] for i in range(num_steps): step_ratio = (i + 1) / num_steps step_x = self.current_pose.position.x + dx * step_ratio step_y = self.current_pose.position.y + dy * step_ratio # Alternate feet (left, right, left, right...) foot = 'left' if i % 2 == 0 else 'right' footsteps.append({ 'position': (step_x, step_y), 'foot': foot, 'timing': i / self.walk_frequency }) return footsteps"
 },
 {
  "chapter": "Week 9",
  "week": 9,
  "title": "Isaac ROS: Hardware-Accelerated Perception and Navigation",
  "heading": "Isaac ROS for Bipedal Humanoid Movement",
  "url": "/docs/week9/isaac-ros",
  "text": "feet (left, right, left, right...) foot = 'left' if i % 2 == 0 else 'right' footsteps.append({ 'position': (step_x, step_y), 'foot': foot, 'timing': i / self.walk_frequency }) return footsteps def execute_bipedal_walk(self): \"\"\"Execute bipedal walking pattern\"\"\" # In Isaac ROS, this would use hardware-accelerated inverse kinematics # and dynamic balance control algorithms optimized for humanoid robots if not self.desired_footsteps: return # Get next footstep next_step = self.desired_footsteps[0] # Calculate required joint angles using inverse kinematics joint_commands = self.calculate_walk_trajectory(next_step) # Publish joint commands joint_state_msg = JointState() joint_state_msg.header.stamp = self.get_clock().now().to_msg() joint_state_msg.name = joint_commands['joint_names'] joint_state_msg.position = joint_commands['positions'] joint_state_msg.velocity = joint_commands['velocities'] joint_state_msg.effort = joint_commands['efforts'] self.joint_cmd_pub.publish(joint_state_msg) # Update balance control self.update_balance_control()"
 },
 {
  "chapter": "Week 9",
  "week": 9,
  "title": "Isaac ROS: Hardware-Accelerated Perception and Navigation",
  "heading": "Isaac ROS for Bipedal Humanoid Movement",
  "url": "/docs/week9/isaac-ros",
  "text": "= joint_commands['velocities'] joint_state_msg.effort = joint_commands['efforts'] self.joint_cmd_pub.publish(joint_state_msg) # Update balance control self.update_balance_control() def calculate_walk_trajectory(self, footstep): \"\"\"Calculate joint trajectory for stepping motion\"\"\" # This would use Isaac ROS' hardware-accelerated inverse kinematics # For demonstration, we'll return a simplified trajectory # Calculate swing leg trajectory swing_trajectory = self.calculate_swing_trajectory(footstep) # Calculate stance leg adjustment stance_adjustment = self.calculate_stance_adjustment() # Calculate hip and torso adjustments for balance balance_adjustment = self.calculate_balance_adjustment() # Combine all adjustments joint_commands = { 'joint_names': [ 'left_hip_pitch', 'left_hip_roll', 'left_hip_yaw', 'left_knee', 'left_ankle_pitch', 'left_ankle_roll', 'right_hip_pitch', 'right_hip_roll', 'right_hip_yaw', 'right_knee', 'right_ankle_pitch', 'right_ankle_roll', 'torso_pitch', 'torso_roll', 'torso_yaw' ], 'positions': [],  # Calculated values 'velocities': [],  # Calculated values 'efforts': []      # Calculated values }"
 },
 {
  "chapter": "Week 9",
  "week": 9,
  "title": "Isaac ROS: Hardware-Accelerated Perception and Navigation",
  "heading": "Isaac ROS for Bipedal Humanoid Movement",
  "url": "/docs/week9/isaac-ros",
  "text": "'right_ankle_roll', 'torso_pitch', 'torso_roll', 'torso_yaw' ], 'positions': [],  # Calculated values 'velocities': [],  # Calculated values 'efforts': []      # Calculated values } # Simplified example: start from a neutral standing pose, then # adjust the joints for this step. A real controller computes # these from inverse kinematics and the planned trajectory. positions = [0.0] * 15  # Neutral standing pose # Adjust for step if footstep['foot'] == 'left': positions[0] = 0.1  # Left hip pitch for lifting positions[4] = 0.05  # Left ankle pitch for toe clearance else: positions[6] = 0.1  # Right hip pitch for lifting positions[10] = 0.05  # Right ankle pitch for toe clearance # Hip adjustments for balance positions[1] = -0.02  # Left hip roll for balance positions[7] = -0.02  # Right hip roll for balance joint_commands['positions'] = positions # No velocity or effort commands in this simplified example joint_commands['velocities'] = [0.0] * 15 joint_commands['efforts'] = [0.0] * 15 return joint_commands"
 },
 {
  "chapter": "Week 9",
  "week": 9,
  "title": "Isaac ROS: Hardware-Accelerated Perception and Navigation",
  "heading": "Isaac ROS for Bipedal Humanoid Movement",
  "url": "/docs/week9/isaac-ros",
  "text": "= positions # No velocity or effort commands in this simplified example joint_commands['velocities'] = [0.0] * 15 joint_commands['efforts'] = [0.0] * 15 return joint_commands def calculate_swing_trajectory(self, footstep): \"\"\"Calculate swing leg trajectory\"\"\" # Calculate parabolic trajectory for foot swing # This would be computed using Isaac ROS' optimized algorithms pass def calculate_stance_adjustment(self): \"\"\"Calculate stance leg adjustments\"\"\" # Adjust stance leg for balance during swing pass def calculate_balance_adjustment(self): \"\"\"Calculate balance adjustments using IMU data\"\"\" if self.imu_data is None: return # Use IMU data for balance feedback roll = self.imu_data.orientation.x pitch = self.imu_data.orientation.y # Calculate corrective torques based on orientation error # This would use Isaac ROS' hardware-accelerated balance controllers pass def update_balance_control(self): \"\"\"Update balance control system\"\"\" # Publish balance control commands balance_msg = Float64MultiArray() balance_msg.data = [0.0, 0.0, 0.0, 0.0]  # Example: [CoM_x, CoM_y, ZMP_x, ZMP_y] self.balance_pub.publish(balance_msg) def main(): rclpy.init() humanoid_nav = IsaacHumanoidNavigation()"
 },
 {
  "chapter": "Week 9",
  "week": 9,
  "title": "Isaac ROS: Hardware-Accelerated Perception and Navigation",
  "heading": "Isaac ROS for Bipedal Humanoid Movement",
  "url": "/docs/week9/isaac-ros",
  "text": "balance_msg.data = [0.0, 0.0, 0.0, 0.0]  # Example: [CoM_x, CoM_y, ZMP_x, ZMP_y] self.balance_pub.publish(balance_msg) def main(): rclpy.init() humanoid_nav = IsaacHumanoidNavigation() try: rclpy.spin(humanoid_nav) except KeyboardInterrupt: humanoid_nav.get_logger().info('Shutting down Isaac humanoid navigation') finally: humanoid_nav.destroy_node() rclpy.shutdown() if __name__ == '__main__': main()"
 },
 {
  "chapter": "Week 9",
  "week": 9,
  "title": "Isaac ROS: Hardware-Accelerated Perception and Navigation",
  "heading": "Efficient Pipeline Configuration",
  "url": "/docs/week9/isaac-ros",
  "text": "from launch import LaunchDescription from launch_ros.actions import ComposableNodeContainer from launch_ros.descriptions import ComposableNode from launch.actions import DeclareLaunchArgument from launch.substitutions import LaunchConfiguration def generate_launch_description(): \"\"\"Generate launch description for optimized Isaac ROS pipeline\"\"\" # Declare launch arguments use_camera = LaunchConfiguration('use_camera', default='true') use_lidar = LaunchConfiguration('use_lidar', default='true') use_imu = LaunchConfiguration('use_imu', default='true')"
 },
 {
  "chapter": "Week 9",
  "week": 9,
  "title": "Isaac ROS: Hardware-Accelerated Perception and Navigation",
  "heading": "Efficient Pipeline Configuration",
  "url": "/docs/week9/isaac-ros",
  "text": "launch arguments use_camera = LaunchConfiguration('use_camera', default='true') use_lidar = LaunchConfiguration('use_lidar', default='true') use_imu = LaunchConfiguration('use_imu', default='true') # Create composable node container for maximum efficiency perception_container = ComposableNodeContainer( name='isaac_ros_perception_container', namespace='', package='rclcpp_components', executable='component_container_mt',  # Multi-threaded container composable_node_descriptions=[ ComposableNode( package='isaac_ros_apriltag', plugin='nvidia::isaac_ros::apriltag::AprilTagNode', name='apriltag_node', parameters=[{ 'size': 0.16, 'max_tags': 64, 'tile_size': 16, 'decimation': 2.0, 'use_realsense': True }], remappings=[ ('image', 'camera/image_rect_color'), ('camera_info', 'camera/camera_info'), ('detections', 'apriltag_detections') ] ), ComposableNode( package='isaac_ros_dnn_inference', plugin='nvidia::isaac_ros::dnn_inference::DNNInferenceNode', name='dnn_inference_node', parameters=[{ 'model_file_path': '/path/to/yolov8_model.plan', 'input_tensor_names': ['images'], 'output_tensor_names': ['output'], 'input_binding_name': 'images', 'output_binding_name': 'output', 'tensorrt_precision': 'fp16', 'max_batch_size': 1 }], remappings=[ ('image', 'camera/image_rect_color'), ('detections', 'dnn_detections') ] ), ComposableNode( package='isaac_ros_vslam', plugin='nvidia::isaac_ros::vslam::VSLAMNode', name='vslam_node', parameters=[{ 'enable_fisheye': False, 'rectified_images': True, 'enable_slam': True, 'enable_occupancy_map': True, 'occupancy_map_resolution': 0.05 }], remappings=[ ('left/camera_info', 'stereo_camera/left/camera_info'), ('left/image_rect_color', 'stereo_camera/left/image_rect_color'), ('right/camera_info', 'stereo_camera/right/camera_info'), ('right/image_rect_color', 'stereo_camera/right/image_rect_color'), ('visual_slam/pose', 'vslam/pose'), ('visual_slam/odometry', 'vslam/odometry') ] ) ], output='screen' )"
 },
 {
  "chapter": "Week 9",
  "week": 9,
  "title": "Isaac ROS: Hardware-Accelerated Perception and Navigation",
  "heading": "Efficient Pipeline Configuration",
  "url": "/docs/week9/isaac-ros",
  "text": "('right/image_rect_color', 'stereo_camera/right/image_rect_color'), ('visual_slam/pose', 'vslam/pose'), ('visual_slam/odometry', 'vslam/odometry') ] ) ], output='screen' ) return LaunchDescription([ perception_container, ])"
 },
 {
  "chapter": "Week 9",
  "week": 9,
  "title": "Isaac ROS: Hardware-Accelerated Perception and Navigation",
  "heading": "Common Issues and Solutions",
  "url": "/docs/week9/isaac-ros",
  "text": "def troubleshoot_isaac_ros(): \"\"\"Common troubleshooting tips for Isaac ROS\"\"\" issues_and_solutions = { \"CUDA_ERROR_OUT_OF_MEMORY\": { \"cause\": \"Insufficient GPU memory for operations\", \"solution\": \"Reduce batch sizes, use smaller input resolutions, or upgrade GPU\" }, \"NODE_NOT_FOUND\": { \"cause\": \"Isaac ROS package not installed properly\", \"solution\": \"Verify installation with 'ros2 run isaac_ros_apriltag isaac_ros_apriltag_node'\" }, \"PERFORMANCE_DEGRADATION\": { \"cause\": \"Pipeline not optimized or CPU/GPU bottleneck\", \"solution\": \"Use composable nodes, optimize QoS settings, check hardware specs\" }, \"CALIBRATION_ISSUES\": { \"cause\": \"Incorrect camera calibration parameters\", \"solution\": \"Re-calibrate cameras using Isaac ROS calibration tools\" } } for issue, details in issues_and_solutions.items(): print(f\"ISSUE: {issue}\") print(f\"  Cause: {details['cause']}\") print(f\"  Solution: {details['solution']}\\n\") if __name__ == \"__main__\": troubleshoot_isaac_ros()"
 },
 {
  "chapter": "Week 9",
  "week": 9,
  "title": "Isaac ROS: Hardware-Accelerated Perception and Navigation",
  "heading": "Hands-on Exercise",
  "url": "/docs/week9/isaac-ros",
  "text": "Create a complete Isaac ROS system: 1. Set up Isaac ROS environment with GPU acceleration 2. Implement AprilTag detection pipeline 3. Create DNN inference for object detection 4. Build VSLAM system for localization 5. Integrate with Nav2 for navigation 6. Optimize the pipeline for real-time performance 7. Test with humanoid robot movement patterns"
 },
 {
  "chapter": "Week 9",
  "week": 9,
  "title": "Isaac ROS: Hardware-Accelerated Perception and Navigation",
  "heading": "Review Questions",
  "url": "/docs/week9/isaac-ros",
  "text": "1. What are the key advantages of Isaac ROS over traditional ROS perception packages? 2. How does hardware acceleration improve robotics perception and navigation? 3. What are the challenges in applying Isaac ROS to humanoid robot navigation? 4. How do you optimize Isaac ROS pipelines for real-time performance?"
 },
 {
  "chapter": "Week 9",
  "week": 9,
  "title": "Isaac ROS: Hardware-Accelerated Perception and Navigation",
  "heading": "Check Your Understanding",
  "url": "/docs/week9/isaac-ros",
  "text": "<Quiz quizId=\"isaac-ros-intro\" questions={ISAAC_PLATFORM_QUIZZES['isaac-ros-intro'].questions} />"
 },
 {
  "chapter": "Week 9",
  "week": 9,
  "title": "Isaac ROS: Hardware-Accelerated Perception and Navigation",
  "heading": "Further Reading",
  "url": "/docs/week9/isaac-ros",
  "text": "- [Isaac ROS Documentation](https://nvidia-isaac-ros.github.io/v/release-2.1/index.html) - [Isaac ROS GitHub Repository](https://github.com/NVIDIA-ISAAC-ROS) - \"Hardware-Accelerated Robotics\" by NVIDIA Developer Documentation - \"Visual SLAM: Past, Present, and Future\" by Mur-Artal and Tardós"
 }
];
