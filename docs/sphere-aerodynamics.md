# Sphere aerodynamics

`evaluateSphereAerodynamics` returns drag and Magnus lift in newtons for caller-supplied SI velocity, wind, angular velocity, radius, density and coefficients. Lift follows the cross product of angular velocity and relative flow. The linear spin law is capped by the supplied maximum lift coefficient. This quasi-steady approximation requires experimental calibration. No world clock or state is owned by this query. Zero relative velocity produces zero force. The returned power is relative to the air.

Load `aerodynamics.evaluateSphere` through `plugin.js`. Run `node --test tests/aerodynamic-sphere.test.js`.
