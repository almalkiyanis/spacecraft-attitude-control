export const scenarios = [
    {
        id: "damping",
        label: "Angular velocity damping",
        url: "/data/angular_velocity_damping.csv",
        defaultSpeed: 1,
        orbital: false
    },
    {
        id: "torque_free",
        label: "Torque-free motion",
        url: "/data/torque_free_rk4.csv",
        defaultSpeed: 1,
        orbital: false
    },
    {
        id: "gravity_gradient",
        label: "Gravity-gradient motion",
        url: "/data/gravity_gradient_motion.csv",
        defaultSpeed: 1,
        orbital: true
    },
    {
        id: "environmental",
        label: "Combined environmental perturbations",
        url: "/data/environmental_perturbations.csv",
        defaultSpeed: 1,
        orbital: true
    }
];