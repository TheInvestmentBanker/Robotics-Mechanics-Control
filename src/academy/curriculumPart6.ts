import type { LearningModule, Lesson } from './types';

function makeLesson(
  moduleId: string,
  order: number,
  partial: Omit<Lesson, 'id' | 'moduleId' | 'order'>
): Lesson {
  return {
    id: `${moduleId}-l${order}`,
    moduleId,
    order,
    ...partial,
  };
}

export const MODULE_10_VISION_AUTOMATION: LearningModule = {
  id: 'm10',
  order: 10,
  title: 'Computer Vision, Visual Servoing & Intelligent Automation',
  subtitle: 'Pinhole Camera Geometry, Classical Perception, 3D Localization, PBVS/IBVS Servoing, Behavior Trees & Autonomous Pick-and-Place',
  lessons: [
    makeLesson('m10', 1, {
      title: 'Pinhole Camera Model & Intrinsic Matrix',
      durationMin: 12,
      objectives: [
        'Derive perspective pixel projection $(u, v)$ from 3D camera-frame coordinates $(X_c, Y_c, Z_c)$.',
        'Relate focal length $(f_x, f_y)$, principal point $(c_x, c_y)$, and horizontal field of view.',
      ],
      conceptExplanation:
        'An ideal pinhole camera maps every 3D point in optical frame $\\{C\\}$ onto the image plane $Z_c = 1$ via perspective division, then scales and shifts normalized coordinates into pixel indices $(u, v)$ using the upper-triangular intrinsic matrix $K$. Points on or behind the optical plane ($Z_c \\le 0$) cannot form physical images.',
      mathLatex: String.raw`\begin{bmatrix} u \\ v \\ 1 \end{bmatrix} \sim K \begin{bmatrix} X_c \\ Y_c \\ Z_c \end{bmatrix} = \begin{bmatrix} f_x & 0 & c_x \\ 0 & f_y & c_y \\ 0 & 0 & 1 \end{bmatrix} \begin{bmatrix} X_c \\ Y_c \\ Z_c \end{bmatrix}, \quad u = f_x \frac{X_c}{Z_c} + c_x`,
      variables: [
        { symbol: 'f_x, f_y', meaning: 'Horizontal and vertical focal lengths in pixels', unit: 'px' },
        { symbol: 'c_x, c_y', meaning: 'Principal point optical center pixel coordinates', unit: 'px' },
        { symbol: 'Z_c', meaning: 'Optical depth along camera forward axis +Z_c', unit: 'm' },
      ],
      derivationSteps: [
        'Use similar triangles between optical ray $(X_c, Y_c, Z_c)$ and focal plane $z = f$ to write $x_{\\text{norm}} = X_c / Z_c$ and $y_{\\text{norm}} = Y_c / Z_c$.',
        'Multiply by pixel pitch sensitivities $(f_x, f_y)$ along pixel columns $u$ and rows $v$.',
        'Translate origin from optical center to top-left pixel corner by adding $(c_x, c_y)$.',
      ],
      engineeringInterpretation:
        'Widening the horizontal field of view decreases $f_x$, packing more of the workspace into the sensor while shrinking the pixel footprint of distant objects.',
      commonMistakes: [
        'Forgetting to reject points with $Z_c \\le 0$, causing points behind the camera to appear inverted inside the image.',
      ],
      practicalExample:
        'Open the `Cam` tab, adjust focal length or FOV slider, and watch the projected wireframe points move symmetrically around $(c_x, c_y)$.',
      visualizer: 'transforms',
      relatedExperimentId: 'exp-25',
      knowledgeCheck: {
        prompt: 'A 3D point lies at $(X_c, Y_c, Z_c) = (0.2, 0.0, 2.0)\\text{ m}$ in a camera with $f_x = 400\\text{ px}, c_x = 160\\text{ px}$. What is its horizontal pixel coordinate $u$?',
        options: ['$u = 200\\text{ px}$', '$u = 160\\text{ px}$', '$u = 240\\text{ px}$', '$u = 120\\text{ px}$'],
        correctIndex: 0,
        explanation: '$u = f_x (X_c / Z_c) + c_x = 400 (0.2 / 2.0) + 160 = 40 + 160 = 200\\text{ px}$.',
      },
    }),

    makeLesson('m10', 2, {
      title: 'Camera Extrinsics & Optical Frame Conventions',
      durationMin: 12,
      objectives: [
        'Contrast robotics Z-up World frame $\\{W\\}$ with standard computer vision optical frame $\\{C\\}$.',
        'Compose eye-in-hand camera poses using $T_W^C = T_W^E\\,T_E^C$ and inverse transform $T_C^W = (T_W^C)^{-1}$.',
      ],
      conceptExplanation:
        'Computer vision libraries overwhelmingly adopt optical frame $\\{C\\}$ where $+X_c$ points right in the image, $+Y_c$ points down along image rows, and $+Z_c$ looks forward along the optical axis. Conversely, our 3D Z-up laboratory World frame $\\{W\\}$ uses $+Z_W$ vertical up. Mapping a World point $p^W$ into pixel space requires transforming by $T_C^W = (T_W^C)^{-1}$ before pinhole projection.',
      mathLatex: String.raw`p^C = R_{WC}^T (p^W - t_{WC}) = T_C^W \, p^W, \qquad T_W^C = T_W^{\text{mount}} \, T_{\text{mount}}^C`,
      variables: [
        { symbol: 'T_W^C', meaning: 'Rigid camera pose expressed in World frame {W}', unit: 'SE(3)' },
        { symbol: 'T_E^C', meaning: 'Fixed hand-eye mounting offset from end-effector to camera', unit: 'SE(3)' },
      ],
      derivationSteps: [
        'Construct unit basis vectors $(x_c, y_c, z_c)$ in World coordinates using forward look direction $z_c$ and right vector $x_c = \\text{normalize}(z_c \\times u_{\\text{up}})$.',
        'Set $y_c = z_c \\times x_c$ so image $+Y_c$ points downward and $\\det([x_c\\; y_c\\; z_c]) = +1$.',
        'Chain mobile base or end-effector kinematics for moving cameras before inverting to $T_C^W$.',
      ],
      engineeringInterpretation:
        'A mismatch between OpenGL camera $-Z$ look convention and optical $+Z_c$ look convention flips image depth signs unless compensated cleanly in the bridge.',
      commonMistakes: [
        'Multiplying $p^W$ by $T_W^C$ instead of $T_C^W = (T_W^C)^{-1}$ when projecting World points.',
      ],
      practicalExample:
        'Toggle between `Fixed Overhead`, `Eye-in-Hand`, and `Mobile Front-Cam` mounts in `Cam` and inspect the camera frustum wireframe in 3D.',
      visualizer: 'transforms',
      relatedExperimentId: 'exp-25',
      knowledgeCheck: {
        prompt: 'In standard computer vision optical coordinates $\\{C\\}$, moving rightward in the image corresponds to which positive axis?',
        options: ['$+X_c$', '$+Y_c$', '$-Z_c$', '$+Z_W$'],
        correctIndex: 0,
        explanation: 'Optical frame $\\{C\\}$ defines $+X_c$ right, $+Y_c$ down, and $+Z_c$ forward along the optical ray.',
      },
    }),

    makeLesson('m10', 3, {
      title: 'Camera Calibration & Reprojection Error',
      durationMin: 12,
      objectives: [
        'Define reprojection error between observed calibration corners and projected 3D board points.',
        'Diagnose how focal length perturbations or optical center errors degrade metric accuracy.',
      ],
      conceptExplanation:
        'Camera calibration estimates intrinsics $K$ and extrinsics by minimizing the squared Euclidean pixel residual between detected checkerboard corners $(u_i^{\\text{obs}}, v_i^{\\text{obs}})$ and forward-projected model points $\\pi(K, T_C^W p_i^W)$. Reporting root-mean-square (RMS) reprojection error gives an immediate quantitative measure of geometric calibration quality.',
      mathLatex: String.raw`e_{\text{reproj}} = \sqrt{\frac{1}{N} \sum_{i=1}^N \left[(u_i - \hat{u}_i)^2 + (v_i - \hat{v}_i)^2\right]} \quad [\text{px}]`,
      variables: [
        { symbol: 'e_{\\text{reproj}}', meaning: 'Root-mean-square pixel reprojection error', unit: 'px' },
        { symbol: 'N', meaning: 'Number of observed checkerboard grid points', unit: 'count' },
      ],
      derivationSteps: [
        'Generate known 3D planar grid coordinates $p_i^W$ across the calibration target.',
        'Project each point through candidate intrinsics $K$ to obtain $(\\hat{u}_i, \\hat{v}_i)$.',
        'Measure mean and RMS residual in pixels against detected corners $(u_i, v_i)$.',
      ],
      engineeringInterpretation:
        'Sub-pixel RMS reprojection error ($< 0.5\\text{ px}$) is typical of a well-calibrated static rig; multi-pixel bias reveals wrong focal length or hand-eye offset.',
      commonMistakes: [
        'Assuming a high-resolution camera automatically yields metric precision without verifying $K$ and mounting extrinsics.',
      ],
      practicalExample:
        'Run `Evaluate Calibration Reprojection` in the `Cam` tab and inject focal bias to observe RMS error grow.',
      visualizer: 'transforms',
      relatedExperimentId: 'exp-25',
      knowledgeCheck: {
        prompt: 'What physical quantity does RMS reprojection error measure during camera calibration?',
        options: [
          'Pixel distance between observed target features and forward-projected 3D model points',
          'Battery voltage drop during shutter exposure',
          'JPEG file compression ratio in megabytes',
          'Maximum joint velocity of the mobile base',
        ],
        correctIndex: 0,
        explanation: 'Reprojection error compares measured 2D image coordinates with the projected predictions of the calibrated 3D geometry.',
      },
    }),

    makeLesson('m10', 4, {
      title: 'Image Filtering & Salt-and-Pepper Noise Suppression',
      durationMin: 11,
      objectives: [
        'Contrast linear $3\\times 3$ Gaussian smoothing with nonlinear $3\\times 3$ median filtering.',
        'Preserve sharp object edges while suppressing impulse pixel outliers.',
      ],
      conceptExplanation:
        'Real image sensors suffer from thermal Gaussian noise and isolated hot/dead impulse pixels. A weighted $3\\times 3$ Gaussian convolution averages local neighborhoods linearly—attenuating high-frequency noise at the cost of edge blur—whereas a nonlinear $3\\times 3$ median filter sorts each neighborhood and picks the middle intensity, erasing isolated impulses without blurring crisp object boundaries.',
      mathLatex: String.raw`G_{3\times 3} = \frac{1}{16}\begin{bmatrix} 1 & 2 & 1 \\ 2 & 4 & 2 \\ 1 & 2 & 1 \end{bmatrix}, \qquad I_{\text{med}}(u,v) = \operatorname{median}_{(i,j)\in\mathcal{N}_{3\times 3}} I(u+i, v+j)`,
      variables: [
        { symbol: 'G_{3\\times 3}', meaning: 'Discrete separable $3\\times 3$ Gaussian smoothing kernel', unit: 'dimensionless' },
        { symbol: '\\mathcal{N}_{3\\times 3}', meaning: 'Nine-pixel neighborhood centered at $(u, v)$', unit: 'px' },
      ],
      derivationSteps: [
        'Sample 2D Gaussian bell weights cleanly onto an integer $3\\times 3$ stencil summing to $16$.',
        'Compute weighted sums for linear blur or sort intensity rank statistics for median filtering.',
        'Clamp boundary coordinates at image edges so resolution remains constant.',
      ],
      engineeringInterpretation:
        'Applying a $3\\times 3$ Gaussian blur before derivative edge detection suppresses spurious gradient spikes across flat surfaces.',
      commonMistakes: [
        'Using large linear blurs against impulse specks, which smears outliers into blotches instead of eliminating them.',
      ],
      practicalExample:
        'Switch between `Gaussian Blur` and `Median 3x3` stages in the `CV/Pose` pipeline viewer to compare filtered outputs.',
      visualizer: 'transforms',
      relatedExperimentId: 'exp-26',
      knowledgeCheck: {
        prompt: 'Why is a $3\\times 3$ median filter superior to a linear mean filter for removing isolated single-pixel white/black salt-and-pepper noise?',
        options: [
          'Extreme outlier intensities move to the ends of the sorted neighborhood and never appear in the median output',
          'Median filtering doubles image width and height',
          'Median filtering computes the Fourier phase spectrum',
          'Linear mean filters require GPU raytracing',
        ],
        correctIndex: 0,
        explanation: 'Order-statistic filtering ignores extreme tail outliers instead of blending them into neighboring pixels.',
      },
    }),

    makeLesson('m10', 5, {
      title: 'Binary Thresholding & Sobel/Canny Edge Detection',
      durationMin: 12,
      objectives: [
        'Compute horizontal and vertical Sobel intensity gradients $(G_x, G_y)$ and gradient magnitude $\\|\\nabla I\\|$.',
        'Explain adaptive thresholding and Canny non-maximum suppression + hysteresis.',
      ],
      conceptExplanation:
        'Classical contour extraction locates boundaries where image brightness changes rapidly. Convolving with $3\\times 3$ Sobel kernels yields gradient components $(G_x, G_y)$ and edge strength $\\sqrt{G_x^2 + G_y^2}$. Non-maximum suppression thins wide edge bands to single-pixel ridges along the gradient normal, and dual-threshold hysteresis keeps weak edge pixels only when connected to strong edges.',
      mathLatex: String.raw`S_x = \begin{bmatrix} -1 & 0 & 1 \\ -2 & 0 & 2 \\ -1 & 0 & 1 \end{bmatrix}, \quad \|\nabla I\| = \sqrt{G_x^2 + G_y^2}, \quad \phi = \operatorname{atan2}(G_y, G_x)`,
      variables: [
        { symbol: 'G_x, G_y', meaning: 'Horizontal and vertical finite-difference image gradients', unit: 'intensity/px' },
        { symbol: '\\phi', meaning: 'Local edge normal direction angle', unit: 'rad' },
      ],
      derivationSteps: [
        'Combine central difference across derivative axis with $[1\\;2\\;1]^T$ smoothing perpendicular to the edge.',
        'Compute gradient magnitude and quantize orientation $\\phi$ into $0^\\circ, 45^\\circ, 90^\\circ, 135^\\circ$ sectors.',
        'Suppress non-peak pixels along $\\phi$ and trace connected chains between low and high hysteresis thresholds.',
      ],
      engineeringInterpretation:
        'Adaptive mean thresholding via integral images adapts locally when table lighting slopes across the workstation.',
      commonMistakes: [
        'Running unsmoothed Sobel on raw noisy images, turning sensor noise into confetti edge pixels.',
      ],
      practicalExample:
        'Select `Sobel Edges` or `Canny Edges` in `CV/Pose` to highlight part boundaries against the gray workstation surface.',
      visualizer: 'transforms',
      relatedExperimentId: 'exp-26',
      knowledgeCheck: {
        prompt: 'In Canny edge detection, what is the role of non-maximum suppression (NMS)?',
        options: [
          'Thin broad gradient ridges into crisp one-pixel-wide local maxima along the gradient direction',
          'Convert RGB colors into HSV saturation values',
          'Invert foreground and background pixels randomly',
          'Multiply camera focal length by two',
        ],
        correctIndex: 0,
        explanation: 'NMS keeps only pixels whose gradient magnitude exceeds both neighbors along the edge normal.',
      },
    }),

    makeLesson('m10', 6, {
      title: 'HSV Color Segmentation & Connected Components',
      durationMin: 12,
      objectives: [
        'Explain why HSV hue separates colored workpieces more reliably than raw RGB under illumination changes.',
        'Handle circular red hue wraparound around $0^\\circ / 360^\\circ$ and extract geometric blob descriptors.',
      ],
      conceptExplanation:
        'Because red, green, and blue intensity channels scale together with lighting brightness, raw RGB thresholding breaks easily in shadows. Transforming to Hue-Saturation-Value (HSV) decouples chromatic hue $H \\in [0^\\circ, 360^\\circ)$ from brightness $V$. Connected-component labeling (8-connectivity BFS) then groups foreground mask pixels into individual parts characterized by area, bounding box, centroid, aspect ratio, and circularity $C = 4\\pi A / P^2$.',
      mathLatex: String.raw`C = \frac{4\pi A}{P^2} \in (0, 1], \qquad \bar{u} = \frac{1}{A}\sum_{(u,v)\in \Omega} u, \qquad \bar{v} = \frac{1}{A}\sum_{(u,v)\in \Omega} v`,
      variables: [
        { symbol: 'A, P', meaning: 'Connected component area (px$^2$) and perimeter (px)', unit: 'px^2, px' },
        { symbol: 'C', meaning: 'Isoperimetric circularity equal to $1$ for an ideal disk', unit: 'dimensionless' },
        { symbol: '(\\bar{u}, \\bar{v})', meaning: 'Zero-order centroid pixel coordinates of detected blob', unit: 'px' },
      ],
      derivationSteps: [
        'Convert RGB triplets to HSV and apply circular hue distance so red intervals like $[340^\\circ, 360^\\circ) \\cup [0^\\circ, 22^\\circ]$ work seamlessly.',
        'Run breadth-first search across 8-connected foreground pixels and discard tiny noise blobs below $A_{\\min}$.',
        'Measure bounding box aspect ratio, area extent, and circularity to label cylinders, blocks, and bars.',
      ],
      engineeringInterpretation:
        'Classical HSV + shape geometry runs deterministically offline in milliseconds without neural networks, while being transparent about its failure under harsh specular glare or severe overlap.',
      commonMistakes: [
        'Forgetting hue wraparound when segmenting red parts near $H = 0^\\circ / 360^\\circ$.',
      ],
      practicalExample:
        'In `CV/Pose`, capture a frame and verify the Red Block, Blue Cylinder, Green Part, and Gold Part each appear in the HSV mask and detection table.',
      visualizer: 'transforms',
      relatedExperimentId: 'exp-26',
      knowledgeCheck: {
        prompt: 'A circular object approaches $C = 4\\pi A / P^2 \\approx 1.0$, whereas a narrow rectangular bar has much smaller circularity and higher aspect ratio. Which classical vision property does $C$ capture?',
        options: [
          'Compactness relative to a circle of equal perimeter',
          'Specular reflection wavelength in nanometers',
          'Camera exposure shutter speed',
          'Distance between optical center and robot base',
        ],
        correctIndex: 0,
        explanation: 'By the isoperimetric inequality, a circle maximizes area for a given perimeter, giving $C = 1$.',
      },
    }),

    makeLesson('m10', 7, {
      title: '3D Object Localization from Pixel + Depth Measurements',
      durationMin: 12,
      objectives: [
        'Back-project segmented 2D centroids $(\\bar{u}, \\bar{v})$ into camera optical coordinates using depth $Z_c$.',
        'Transform localized camera points into World $\\{W\\}$ and end-effector frames for grasping.',
      ],
      conceptExplanation:
        'A single 2D pixel $(\\bar{u}, \\bar{v})$ only defines a 3D ray through the camera optical center. Combining pixel measurements with depth $Z_c$ (from depth buffer or known table plane intersection) uniquely recovers camera-frame point $p^C$, which rigid body transform $T_W^C$ lifts into World frame $\\{W\\}$ so the manipulator knows where to reach.',
      mathLatex: String.raw`p^C = Z_c \begin{bmatrix} \frac{\bar{u} - c_x}{f_x} \\ \frac{\bar{v} - c_y}{f_y} \\ 1 \end{bmatrix}, \qquad p^W = R_{WC}\,p^C + t_{WC}`,
      variables: [
        { symbol: 'Z_c', meaning: 'Measured optical depth to object surface at centroid', unit: 'm' },
        { symbol: 'p^W', meaning: 'Estimated 3D object position in World frame {W}', unit: 'm' },
      ],
      derivationSteps: [
        'Invert the intrinsic projection equations at pixel centroid $(\\bar{u}, \\bar{v})$ scaled by $Z_c$.',
        'Evaluate ray direction normalization and propagate pixel quantization / depth variance.',
        'Transform homogeneous vector $[p^C; 1]$ through $T_W^C$ to obtain World pose $\\hat{p}^W$.',
      ],
      engineeringInterpretation:
        'Because lateral error scales with depth ($\\Delta X_c = Z_c \\Delta u / f_x$), mounting the camera closer to the workstation dramatically tightens grasp accuracy.',
      commonMistakes: [
        'Neglecting half the part height when using surface depth $Z_c$ versus part center height on the table.',
      ],
      practicalExample:
        'Compare Estimated $\\hat{p}^W$ against Ground Truth $p^W$ in `CV/Pose`, then toggle sensor noise to inspect millimeter localization error.',
      visualizer: 'transforms',
      relatedExperimentId: 'exp-26',
      knowledgeCheck: {
        prompt: 'If pixel centroid error $\\Delta u = 2\\text{ px}$ at $f_x = 400\\text{ px}$ and depth doubles from $Z_c = 1.0\\text{ m}$ to $2.0\\text{ m}$, how does lateral 3D localization error change?',
        options: ['Doubles from $5\\text{ mm}$ to $10\\text{ mm}$', 'Halves to $2.5\\text{ mm}$', 'Remains unchanged', 'Drops to zero'],
        correctIndex: 0,
        explanation: '$\\Delta X_c = Z_c \\Delta u / f_x$ scales linearly with depth $Z_c$.',
      },
    }),

    makeLesson('m10', 8, {
      title: 'Temporal Object Tracking & Track-Loss Uncertainty',
      durationMin: 11,
      objectives: [
        'Associate detections across sequential frames using nearest-neighbor Euclidean gating.',
        'Model track age, estimated velocity, and confidence decay during occlusion or target loss.',
      ],
      conceptExplanation:
        'Single-frame perception flickers whenever glare, fast motion, or brief occlusion hides a part. A lightweight nearest-neighbor tracker matches current 3D detections against predicted track positions within a spatial gate, low-pass filters velocity $v = \\Delta p / \\Delta t$, and increases uncertainty / decays confidence across missed frames before reporting `lost`.',
      mathLatex: String.raw`\hat{p}_{k|k} = \hat{p}_{k|k-1} + \alpha\,(z_k - \hat{p}_{k|k-1}), \qquad c_{k} = \max(0,\, c_{k-1} - \lambda_{\text{miss}}\Delta t)`,
      variables: [
        { symbol: '\\alpha', meaning: 'Detection fusion smoothing gain', unit: 'dimensionless' },
        { symbol: 'c_k', meaning: 'Track confidence scalar in $[0, 1]$', unit: 'dimensionless' },
      ],
      derivationSteps: [
        'Propagate prior position using velocity estimate $\\hat{p}_{k|k-1} = \\hat{p}_{k-1} + \\hat{v}_{k-1}\\Delta t$.',
        'Match candidate detections inside gate radius; reject outliers farther than $r_{\\text{gate}}$.',
        'Decay confidence and expand position covariance whenever consecutive missed frames occur.',
      ],
      engineeringInterpretation:
        'Task planners should not trigger emergency drops on a single missed frame; bounded coasting (`lost` threshold) absorbs brief sensor blinks cleanly.',
      commonMistakes: [
        'Accepting arbitrary nearest neighbors across the entire table without a distance gate, causing identity swaps between parts.',
      ],
      practicalExample:
        'Inject noise or rotate the camera away in `Cam`/`CV/Pose` and observe the tracker state transition cleanly from `active` to `lost`.',
      visualizer: 'transforms',
      relatedExperimentId: 'exp-26',
      knowledgeCheck: {
        prompt: 'Why does a visual object tracker enforce a spatial gating threshold during frame-to-frame association?',
        options: [
          'Prevent associating a distant unrelated object or outlier blip with the tracked part identity',
          'Force focal length $f_x$ to equal $f_y$',
          'Delete color channels from RGB buffers',
          'Lock manipulator joint velocities to zero',
        ],
        correctIndex: 0,
        explanation: 'Gating rejects implausible jumps larger than physically possible motion between frames.',
      },
    }),

    makeLesson('m10', 9, {
      title: 'Visual Servoing: PBVS vs IBVS Control Architectures',
      durationMin: 13,
      objectives: [
        'Compare Position-Based Visual Servoing (PBVS) in 3D Cartesian space against Image-Based Visual Servoing (IBVS) in 2D pixel space.',
        'Write the proportional pixel-error feedback law and understand eye-in-hand camera velocity coupling.',
      ],
      conceptExplanation:
        'Visual servoing closes the control loop directly around camera observations. Position-Based Visual Servoing (PBVS) first reconstructs target 3D pose from image features and servos in $SE(3)$, ensuring straight Cartesian tool paths but risking target exit from the field of view. Image-Based Visual Servoing (IBVS) drives 2D image features $s = [u, v]^T$ straight toward desired pixel coordinates $s^*$ via the interaction matrix $L_s$.',
      mathLatex: String.raw`e_{\text{IBVS}} = s - s^* = \begin{bmatrix} u - u^* \\ v - v^* \end{bmatrix}, \qquad v_c = -\lambda \, L_s^+\, e_{\text{IBVS}}`,
      variables: [
        { symbol: 's, s^*', meaning: 'Current and desired 2D image feature coordinates', unit: 'px' },
        { symbol: 'v_c', meaning: 'Commanded camera spatial twist $[v_{cx}, v_{cy}, v_{cz}, \\omega_{cx}, \\omega_{cy}, \\omega_{cz}]^T$', unit: 'm/s, rad/s' },
        { symbol: '\\lambda', meaning: 'Positive exponential convergence gain', unit: '1/s' },
      ],
      derivationSteps: [
        'Differentiate image feature vector $s$ with respect to camera twist $v_c$: $\\dot{s} = L_s v_c$.',
        'Select exponential error decay $\\dot{e} = -\\lambda e$, giving desired feature velocity $\\dot{s} = -\\lambda (s - s^*)$.',
        'Solve via damped pseudoinverse $v_c = -\\lambda L_s^+ e$ and map camera twist into arm joint rates $\\dot{q}$.',
      ],
      engineeringInterpretation:
        'IBVS keeps the object centered in the camera image during visual alignment, while PBVS excels once depth and metric CAD geometry are accurately known.',
      commonMistakes: [
        'Applying wrong camera-to-end-effector adjoint rotation when mapping camera twist $v_c$ into arm joint space.',
      ],
      practicalExample:
        'Switch between `IBVS` and `PBVS` modes in the `Servo` tab and watch the feature path in pixel space converge onto target crosshair $(u^*, v^*)$.',
      visualizer: 'jacobian',
      relatedExperimentId: 'exp-27',
      knowledgeCheck: {
        prompt: 'What is the primary distinction between IBVS and PBVS?',
        options: [
          'IBVS defines control error directly in 2D image pixel features $s - s^*$, whereas PBVS estimates and controls error in 3D Cartesian pose',
          'IBVS requires GPS satellites while PBVS uses LiDAR',
          'PBVS cannot compute joint velocities',
          'IBVS only drives wheeled bases and never manipulators',
        ],
        correctIndex: 0,
        explanation: 'IBVS closes the loop on image-plane measurements, whereas PBVS closes the loop in reconstructed 3D pose space.',
      },
    }),

    makeLesson('m10', 10, {
      title: 'The Image Jacobian $L_s$ & Damped Twist Mapping',
      durationMin: 13,
      objectives: [
        'Interpret each column of the $2\\times 6$ pinhole point interaction matrix $L_s(u, v, Z_c)$.',
        'Use damped least squares to invert $L_s$ safely and map camera velocity twist to robot joints $\\dot{q}$.',
      ],
      conceptExplanation:
        'Differentiating the pinhole equations yields the exact $2\\times 6$ Image Jacobian (interaction matrix) linking 2D feature motion $\\dot{s} = [\\dot{u}, \\dot{v}]^T$ to 6D camera twist $v_c = [v, \\omega]^T$. Normalized coordinates $x = (u-c_x)/f_x$ and $y = (v-c_y)/f_y$ reveal how translational gain decays as $1/Z_c$ while rotational coupling depends quadratically on $(x, y)$.',
      mathLatex: String.raw`L_s = \begin{bmatrix} -\frac{f_x}{Z_c} & 0 & \frac{u-c_x}{Z_c} & f_x x y & -f_x(1+x^2) & f_x y \\ 0 & -\frac{f_y}{Z_c} & \frac{v-c_y}{Z_c} & f_y(1+y^2) & -f_y x y & -f_y x \end{bmatrix}, \quad \dot{q} = J_e^+ \operatorname{Ad}_{EC} v_c`,
      variables: [
        { symbol: 'L_s', meaning: 'Image interaction matrix mapping camera twist to pixel velocity', unit: 'px/(m/s), px/(rad/s)' },
        { symbol: 'x, y', meaning: 'Normalized pinhole coordinates $(u-c_x)/f_x, (v-c_y)/f_y$', unit: 'rad' },
      ],
      derivationSteps: [
        'Differentiate $x = X_c/Z_c$ using optical rigid-body velocity $\\dot{p}^C = -v - \\omega \\times p^C$.',
        'Multiply normalized rates $(\\dot{x}, \\dot{y})$ by focal lengths $(f_x, f_y)$ to obtain pixel rates $(\\dot{u}, \\dot{v})$.',
        'Stack rows for multi-point features if orientation is constrained, or solve damped least-squares $(L_s^T L_s + \\mu^2 I)^{-1} L_s^T$ cleanly for point alignment.',
      ],
      engineeringInterpretation:
        'Notice that a single tracked pixel point gives $2$ equations for $6$ camera twist DOF ($\\operatorname{rank} \\le 2$), so minimum-norm damped pseudoinverse moves only the necessary DOFs without drift.',
      commonMistakes: [
        'Neglecting focal length scaling $f_x, f_y$ when using raw pixel errors alongside normalized interaction matrices.',
      ],
      practicalExample:
        'Inspect live Image Jacobian conditioning and damped joint velocity magnitudes inside `Servo`.',
      visualizer: 'jacobian',
      relatedExperimentId: 'exp-27',
      knowledgeCheck: {
        prompt: 'How do translational columns of the Image Jacobian $L_s$ behave as object depth $Z_c$ increases?',
        options: [
          'They scale inversely with depth ($1/Z_c$), making pixels move more slowly for the same camera translation',
          'They grow quadratically with $Z_c^2$',
          'They become independent of $Z_c$',
          'They change sign randomly',
        ],
        correctIndex: 0,
        explanation: 'Distant objects subtend smaller angular changes per meter of camera translation ($1/Z_c$).',
      },
    }),

    makeLesson('m10', 11, {
      title: 'Visual Servoing Failure Modes: FOV Loss & Singularities',
      durationMin: 12,
      objectives: [
        'Predict failure modes when features exit image boundaries, depth estimates fail, or arm Jacobian becomes singular.',
        'Design safe servo termination and velocity-clamping guards.',
      ],
      conceptExplanation:
        'Closed-loop visual servoing fails catastrophically if left unguarded: aggressive gains can kick the feature outside the image boundary (`fov-loss`), invalid depth $Z_c \\le 0$ corrupts $L_s$, or near-singular arm postures cause exploding joint speeds $\\|\\dot{q}\\| \\to \\infty$. Production controllers verify feature bounds, depth validity, manipulator conditioning, and joint limits at every control tick.',
      mathLatex: String.raw`0 \le u \le W,\; 0 \le v \le H,\quad Z_c > Z_{\min},\quad \dot{q}_j = \operatorname{clamp}\!\left(\dot{q}_j,\,-\dot{q}_{\max},\,\dot{q}_{\max}\right)`,
      variables: [
        { symbol: 'W, H', meaning: 'Camera sensor width and height in pixels', unit: 'px' },
        { symbol: 'Z_{\\min}', meaning: 'Minimum positive safe optical standoff depth', unit: 'm' },
      ],
      derivationSteps: [
        'Verify target detection stays inside $[0, W) \\times [0, H)$ before evaluating $L_s$.',
        'Guard against $Z_c \\le 0$ and apply Levenberg-Marquardt damping on both $L_s$ and $J(q)$.',
        'Halt gracefully with explicit diagnostic status (`fov-loss`, `singularity`, `max-steps`) whenever bounds break.',
      ],
      engineeringInterpretation:
        'A visual servo loop should fail loudly with an explicit diagnostic reason rather than blind integration on stale or missing image features.',
      commonMistakes: [
        'Holding the last nonzero velocity command blindly after target loss, slamming the arm into table obstacles.',
      ],
      practicalExample:
        'Run `Test FOV-Loss` or set extreme target pixel offset `(20, 20)` in `Servo` to observe explicit safety termination.',
      visualizer: 'jacobian',
      relatedExperimentId: 'exp-27',
      knowledgeCheck: {
        prompt: 'What is the safest immediate response when a visual servoing loop detects that the tracked object has exited the camera field of view (`fov-loss`)?',
        options: [
          'Halt joint velocity commands and escalate a clear perception-loss fault status to the task supervisor',
          'Double proportional gain $\\lambda$ indefinitely',
          'Set depth $Z_c = -1.0\\text{ m}$',
          'Invert the joint sign convention',
        ],
        correctIndex: 0,
        explanation: 'Never command open-loop blind motion when visual feedback disappears; stop safely and notify the planner.',
      },
    }),

    makeLesson('m10', 12, {
      title: 'Finite State Machines vs Behavior Trees',
      durationMin: 12,
      objectives: [
        'Contrast state-transition graphs (FSMs) with hierarchical reactive Behavior Trees (BTs).',
        'Explain why Behavior Trees scale cleanly when fault recovery and fallback branches grow.',
      ],
      conceptExplanation:
        'Finite State Machines (FSMs) define explicit states and edge transitions, working cleanly for small fixed cycles ($3$–$6$ states). However, adding global abort, battery check, or re-grasp fallbacks forces $O(N^2)$ cross-transitions across states. Behavior Trees replace flat transitions with composable subtrees returning uniform status signals (`success`, `failure`, `running`), enabling modular reactivity.',
      mathLatex: String.raw`\text{BT Node Tick}: \mathcal{S}_{\text{ctx}} \mapsto \{\text{idle}, \text{running}, \text{success}, \text{failure}, \text{cancelled}\}`,
      variables: [
        { symbol: '\\mathcal{S}_{\\text{ctx}}', meaning: 'Shared deterministic blackboard / mission state ticked each step', unit: 'struct' },
      ],
      derivationSteps: [
        'List transitions required when adding a vision re-check fault handler to a 6-state FSM.',
        'Compare against wrapping a Behavior Tree Sequence inside a Selector fallback branch.',
        'Recognize modularity: subtrees do not need to know who called them or what executes next.',
      ],
      engineeringInterpretation:
        'Use FSMs for tightly coupled low-level hardware modes (Idle/Move/Grip) and Behavior Trees for high-level mission orchestration and fault tolerance.',
      commonMistakes: [
        'Trying to encode deeply nested recovery fallbacks inside flat FSM transitions until diagrams become unmaintainable spaghetti.',
      ],
      practicalExample:
        'Compare the FSM and Behavior Tree execution traces side by side in the `BT` tab.',
      visualizer: 'trajectory',
      relatedExperimentId: 'exp-28',
      knowledgeCheck: {
        prompt: 'Why are Behavior Trees generally preferred over flat FSMs as autonomous robotics missions add multiple fallback and fault-recovery branches?',
        options: [
          'Compositional subtrees return uniform `running/success/failure` statuses without quadratic transition wiring',
          'Behavior Trees eliminate the need for inverse kinematics',
          'FSMs cannot execute sequentially',
          'Behavior Trees run strictly on neural weights',
        ],
        correctIndex: 0,
        explanation: 'Uniform node return contracts decouple subtrees so recovery behaviors add locally instead of rewiring every state.',
      },
    }),

    makeLesson('m10', 13, {
      title: 'Behavior Tree Composites, Decorators & Reactivity',
      durationMin: 12,
      objectives: [
        'Trace exact tick propagation for `Sequence`, `Selector` (Fallback), `Condition`, `Action`, `Wait`, `Retry`, and `Timeout` nodes.',
        'Distinguish synchronous one-tick completion from asynchronous multi-tick `running` leaves.',
      ],
      conceptExplanation:
        'Every Behavior Tree tick walks top-down from the root. A `Sequence` runs children left-to-right, failing immediately if any child fails and returning `running` while a child runs. A `Selector` acts as a fallback: it tries options until one succeeds. Decorators wrap a single child to enforce safety timeouts (`Timeout`) or bounded recovery attempts (`Retry`).',
      mathLatex: String.raw`\text{Seq}(c_1, \dots, c_k) = \bigwedge_{i=1}^k c_i, \qquad \text{Sel}(c_1, \dots, c_k) = \bigvee_{i=1}^k c_i`,
      variables: [
        { symbol: '\\text{Seq}', meaning: 'Logical AND composite requiring all children to succeed in order', unit: 'composite' },
        { symbol: '\\text{Sel}', meaning: 'Logical OR fallback composite succeeding on first successful child', unit: 'composite' },
      ],
      derivationSteps: [
        'Evaluate `Condition` guards synchronously on the current blackboard state.',
        'Propagate `running` upwards whenever a multi-step motion action is still in progress.',
        'Enforce `Timeout(T)` and `Retry(N)` deterministically using explicit elapsed tick counters—never blind `sleep()`.',
      ],
      engineeringInterpretation:
        'Re-evaluating higher-priority condition nodes or selectors from the root gives Behavior Trees reactive preemption when faults occur mid-motion.',
      commonMistakes: [
        'Using blocking delays inside node implementations instead of returning `running` cleanly on each discrete tick.',
      ],
      practicalExample:
        'Step tick-by-tick through the Behavior Tree in `BT`, inspecting active node highlights and fault-branch fallback under injected failure.',
      visualizer: 'trajectory',
      relatedExperimentId: 'exp-28',
      knowledgeCheck: {
        prompt: 'In a Behavior Tree `Selector` (Fallback) node with two children, when does the second child execute?',
        options: [
          'Only when the first child returns `failure`',
          'Always after the first child returns `success`',
          'Simultaneously on every tick regardless of child 1 status',
          'Never during autonomous execution',
        ],
        correctIndex: 0,
        explanation: 'A Selector succeeds immediately if its first option succeeds and invokes fallback child 2 only on `failure`.',
      },
    }),

    makeLesson('m10', 14, {
      title: 'Task-to-Motion Planning Bridge & Precondition Guards',
      durationMin: 12,
      objectives: [
        'Connect discrete symbolic task states (`targetDetected`, `atPickPose`, `holdingPart`) to continuous metric planners.',
        'Validate kinematic reachability and arm-vs-workstation collisions before transitioning to grasp.',
      ],
      conceptExplanation:
        'High-level task decisions fail in physical robots unless grounded in geometric feasibility checks. Bridging task and motion requires validating symbolic preconditions (`hasDetection`, `pathPlanned`) alongside continuous feasibility checks: grid $A^*$ reachability for the mobile base, inverse kinematics existence across candidate branches, and capsule-link collision clearance against workspace obstacles.',
      mathLatex: String.raw`\text{Feasible}(p^W) \iff \exists\,\text{Path}_{A^*}(\mathbf{x}_b \to \mathbf{x}_{\text{pick}}) \;\wedge\; \exists\,q:\; \text{IK}(p^W) \land \neg\text{Collision}(q)`,
      variables: [
        { symbol: '\\mathbf{x}_{\\text{pick}}', meaning: 'Collision-clear standoff mobile base pose near target table', unit: 'SE(2)' },
        { symbol: '\\text{Collision}(q)', meaning: 'Exact link-capsule vs workstation/pedestal interference predicate', unit: 'boolean' },
      ],
      derivationSteps: [
        'Query 3D target localization $\\hat{p}^W$ from the perception subsystem.',
        'Compute a navigable mobile standoff pose $\\mathbf{x}_{\\text{pick}}$ respecting both arm reach and chassis clearance.',
        'Filter IK branches through the multi-body collision validator before issuing joint trajectory commands.',
      ],
      engineeringInterpretation:
        'Checking IK feasibility and collision clearance *before* moving prevents driving across the lab only to get stuck at an unreachable corner.',
      commonMistakes: [
        'Selecting an arbitrary IK solution without checking elbow-up vs pedestal clearance against workspace tables.',
      ],
      practicalExample:
        'Inspect candidate IK selection and collision clearance logs inside `Mission` during Stage 4 (`Reach & Grasp`).',
      visualizer: 'ik',
      relatedExperimentId: 'exp-29',
      knowledgeCheck: {
        prompt: 'Why must continuous IK and collision checks gate symbolic `PickPart` task actions?',
        options: [
          'A detected object might be geometrically unreachable or cause a link collision even though the camera sees it clearly',
          'IK checks convert meters to pixels',
          'Collision checks replace odometry sensors',
          'Behavior Trees cannot represent strings without IK',
        ],
        correctIndex: 0,
        explanation: 'Visual visibility does not imply kinematic reachability or collision-free execution.',
      },
    }),

    makeLesson('m10', 15, {
      title: 'Robotic Assembly Automation & Verification Tolerances',
      durationMin: 12,
      objectives: [
        'Contrast geometric pose-and-tolerance assembly verification with true contact/press-fit physics.',
        'Implement deterministic part placement checks against colored sorting bins and slots.',
      ],
      conceptExplanation:
        'Automated assembly lines route visually inspected components into mating slots or sorting bins and verify quality afterward. Within a kinematic and geometric laboratory, assembly verification checks translational distance $\\|p_{\\text{part}} - p_{\\text{slot}}\\| \\le \\varepsilon_{\\text{pos}}$ and vertical seating tolerance after gripper release—clearly distinguishing geometric placement checking from elastic press-fit deformation.',
      mathLatex: String.raw`\|p_{\text{placed}} - p_{\text{target}}\|_2 \le \varepsilon_{\text{pos}}, \qquad \text{Pass} \iff \text{inTolerance} \;\wedge\; \text{colorMatch}`,
      variables: [
        { symbol: '\\varepsilon_{\\text{pos}}', meaning: 'Allowable Euclidean placement error threshold', unit: 'm' },
        { symbol: 'p_{\\text{placed}}', meaning: 'Final released part World position on destination station', unit: 'm' },
      ],
      derivationSteps: [
        'Assign target bin or fixture slot coordinates per part ID or classified color.',
        'Transfer payload rigidly along stowed mobile + arm kinematics to destination drop height.',
        'Release grasp, measure placement error, and record `verified` pass/fail audit status.',
      ],
      engineeringInterpretation:
        'Explicitly separating geometric tolerance checks from unmodeled compliance/friction prevents confusing kinematic reachability with peg-in-hole insertion physics.',
      commonMistakes: [
        'Claiming physical jam/press-fit force simulation when only rigid kinematic seating tolerances are evaluated.',
      ],
      practicalExample:
        'Open `Mission`, compare `Vision Pick & Place`, `Color Sorting`, and `Multi-Step Assembly`, and inspect final mm placement errors.',
      visualizer: 'trajectory',
      relatedExperimentId: 'exp-29',
      knowledgeCheck: {
        prompt: 'What does `verifyAssemblyPlacement` confirm after releasing a grasped component onto a target bin?',
        options: [
          'Geometric Euclidean position error between released part and target slot lies within specified tolerance',
          'Plastic shear strain inside aluminum alloy fasteners',
          'Motor winding temperature in degrees Celsius',
          'Camera focal length calibration curve',
        ],
        correctIndex: 0,
        explanation: 'Our rigid kinematic simulator verifies metric placement proximity and sorting correspondence cleanly.',
      },
    }),

    makeLesson('m10', 16, {
      title: 'End-to-End Vision-Guided Mobile Manipulation',
      durationMin: 14,
      objectives: [
        'Trace data flow from synthetic camera rendering through HSV segmentation, 3D pose, $A^*$ navigation, IK grasp, and placement.',
        'Maintain frame consistency across World $\\{W\\}$, Mobile Base $\\{B\\}$, Arm $\\{0\\}$, Optical $\\{C\\}$, and Tool $\\{E\\}$.',
      ],
      conceptExplanation:
        'True robotic autonomy integrates perception, planning, mobility, and manipulation into one closed pipeline. Our platform renders the live workstation through a pinhole camera, detects parts via HSV + connected components, lifts 2D centroids to World $\\{W\\}$, routes the differential-drive base with grid $A^*$ + Pure Pursuit, picks via collision-checked PUMA 560 IK, stows, drives to the destination bin, and places with tolerance verification.',
      mathLatex: String.raw`\text{Image} \xrightarrow{\text{HSV+CC}} (\bar{u},\bar{v}) \xrightarrow{T_W^C, Z_c} \hat{p}^W \xrightarrow{A^* + \text{IK}} \big(\mathbf{x}_b(t), q(t)\big) \xrightarrow{\text{Place}} \|e_{\text{place}}\| \le \varepsilon`,
      variables: [
        { symbol: '\\hat{p}^W', meaning: 'Visually localized 3D World coordinate feeding planner', unit: 'm' },
        { symbol: '(\mathbf{x}_b(t), q(t))', meaning: 'Coordinated mobile-base and 6-DOF manipulator trajectory', unit: 'SE(2) × R^6' },
      ],
      derivationSteps: [
        'Capture scene frame and isolate target part via HSV color mask + circularity check.',
        'Back-project centroid through calibrated $K^{-1}$ and camera extrinsics $T_W^C$.',
        'Execute Behavior Tree nodes cleanly across Scan -> Plan -> Transit -> Pick -> Stow -> Deliver -> Verify.',
      ],
      engineeringInterpretation:
        'Every coordinate conversion defect anywhere in the chain—optical $+Y_c$ sign, base standoff clearance, or IK frame transform—manifests immediately in missed grasps.',
      commonMistakes: [
        'Hardcoding target pickup coordinates instead of feeding the live vision-estimated pose into navigation and IK.',
      ],
      practicalExample:
        'Press `Run Mission` in the `Mission` tab and watch the entire 7-stage Behavior Tree mission execute live in the 3D viewport.',
      visualizer: 'trajectory',
      relatedExperimentId: 'exp-29',
      knowledgeCheck: {
        prompt: 'In an end-to-end vision-guided pick-and-place mission, where do target pickup coordinates originate?',
        options: [
          'From back-projecting the segmented 2D image detection with depth $Z_c$ through camera extrinsics $T_W^C$',
          'From random uniform sampling across the entire room',
          'From battery voltage telemetry',
          'From LiDAR wall intensity alone',
        ],
        correctIndex: 0,
        explanation: 'Perception provides the live 3D World target pose consumed by navigation and arm IK.',
      },
    }),

    makeLesson('m10', 17, {
      title: 'Fault Injection, Watchdogs & Deterministic Recovery',
      durationMin: 12,
      objectives: [
        'Analyze system behavior under three injected faults: perception target loss, unreachable goal, and arm obstacle collision.',
        'Enforce safe cancel/reset and explicit diagnostic states across mission ticks.',
      ],
      conceptExplanation:
        'Credible automation must be tested against faults, not just sunny-day demos. Our mission supervisor supports fault injection for missing/lost targets (`fault-perception`), unreachable workstation coordinates (`fault-unreachable`), and blocked collision paths (`fault-collision`). When any guard trips, the Behavior Tree halts active actuation cleanly, surfaces exact fault telemetry, and supports safe cancel and reset.',
      mathLatex: String.raw`\text{Fault}(\text{perc} \lor \text{reach} \lor \text{coll}) \implies \dot{\mathbf{x}}_b = 0,\; \dot{q} = 0,\; \text{Status} = \text{failed}`,
      variables: [
        { symbol: '\\text{Status}', meaning: 'Explicit mission execution terminal state (`idle|running|completed|failed|cancelled`)', unit: 'enum' },
      ],
      derivationSteps: [
        'Detect missed target detection after perception scan retry bounds exhaust.',
        'Catch $A^*$ grid failure or IK reachability impossibility before commanding wheel or joint motion.',
        'Catch predicted link-obstacle interference during arm approach and abort cleanly.',
      ],
      engineeringInterpretation:
        'Testing fault paths explicitly guarantees no silent infinite loops, NaN torques, or phantom grasps corrupt simulator state.',
      commonMistakes: [
        'Swallowing exceptions silently or leaving payload flags latched `grasped = true` after a failed mission abort.',
      ],
      practicalExample:
        'Select `Fault: Perception Loss`, `Fault: Unreachable`, and `Fault: Collision` in `Mission` and verify safe halt + Reset recovery.',
      visualizer: 'trajectory',
      relatedExperimentId: 'exp-29',
      knowledgeCheck: {
        prompt: 'When fault injection triggers an unreachable target during task planning, what should the Behavior Tree mission controller do?',
        options: [
          'Transition to explicit `failed` state with diagnostic message and zero motion commands',
          'Clamp coordinates silently and grasp empty air',
          'Restart infinite retries with no retry bound',
          'Turn off joint limits',
        ],
        correctIndex: 0,
        explanation: 'Deterministic failure reporting and safe zero-motion halts prevent silent corrupted execution.',
      },
    }),

    makeLesson('m10', 18, {
      title: 'System Validation, Determinism & Classical Vision Limits',
      durationMin: 12,
      objectives: [
        'Identify realistic boundaries of classical color/edge vision vs deep learned perception.',
        'Review deterministic verification invariants across camera, CV, servoing, BT, and mobile manipulation.',
      ],
      conceptExplanation:
        'Classical vision pipelines (Gaussian/Median filtering, Sobel/Canny edges, HSV thresholds, geometric shape descriptors) deliver transparent, explainable, ₹0-cost offline performance on well-lit industrial cells. Understanding their boundaries—sensitivity to severe specular reflection, heavy occlusion, and textured clutter—shows engineering maturity and motivates where modern learned detectors complement classical geometry.',
      mathLatex: String.raw`\text{Verify}: \text{Projection RMS} + \text{Mask IoU} + \|e_{\text{IBVS}}\| + \text{BT Trace} + \text{Place Error} \le \varepsilon`,
      variables: [
        { symbol: '\\text{BT Trace}', meaning: 'Ordered deterministic audit log of state transitions and sensor reads', unit: 'log' },
      ],
      derivationSteps: [
        'Audit each subsystem independently: camera projection, HSV localization error, IBVS decay, BT fallback, and mission delivery.',
        'Contrast deterministic seeded simulation with noisy uncalibrated lighting conditions.',
        'Document engineering honesty boundaries clearly in experiment reports.',
      ],
      engineeringInterpretation:
        'A reliable robotics stack pairs unit-tested mathematical invariants at every interface with clear documentation of physical modeling scope.',
      commonMistakes: [
        'Overselling rigid color segmentation as universal arbitrary-object perception under uncontrolled lighting.',
      ],
      practicalExample:
        'Export an Academy JSON/Markdown Lab Report after completing Module 10 experiments and inspect all captured telemetry fields.',
      visualizer: 'transforms',
      relatedExperimentId: 'exp-29',
      knowledgeCheck: {
        prompt: 'What is a known fundamental limitation of pure HSV color thresholding + connected-component blob detection compared with modern learned perception?',
        options: [
          'Sensitivity to severe lighting shifts, specular glare, camouflage backgrounds, and heavily occluded overlapping parts',
          'Inability to compute centroid pixel coordinates $(\\bar{u}, \\bar{v})$',
          'Inability to run locally without cloud GPUs',
          'Requirement to calibrate robot DH link masses first',
        ],
        correctIndex: 0,
        explanation: 'Color-based classical segmentation excels in controlled cells but struggles with severe glare, shadows, and overlapping clutter.',
      },
    }),
  ],
};
