# Context

- A small robot drives in a flat and builds a map of the objects its camera sees.
- Each sighting is placed on the map from one camera picture. Places are rough: often
  20-50 cm off, more for objects far away. Labels are also rough: the same object can get
  different labels from different pictures (a pouf called box, sofa or cabinet).
- The camera is 10.8 cm above the floor, greyscale, 160 × 120 pixels. The same object looks
  very different from close up and from far away, and from another side.

# Your task

You get a NEW sighting and the KNOWN objects near where it was placed, each as a zoomed-in
picture with the object in a red box. Decide:
- `same`: the new sighting is one of the known objects (say which). Look at shape, colour,
  texture, parts (legs, wheels, a pot), and how its size and place fit.
- `new`: it is a different object. Being close on the map is not enough to be the same:
  different objects often stand close together or overlap on the map (a chair pushed under
  a table, a box beside a sofa).
- `ignore`: the new sighting isn't a real object (a wall, a shadow, a reflection).

Answer with one call to `decide`. Don't answer in text.
