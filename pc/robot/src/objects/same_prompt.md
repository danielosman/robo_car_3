# Context

- A small robot drives in a flat and builds a map of the objects its camera sees.
- Each object on the map is worked out from boxes found in camera pictures. Places are
  rough: often 20-50 cm off, more for objects far away. Labels are also rough: the same
  object can get different labels from different pictures (a pouf called box, sofa or
  cabinet; dining chairs called table).
- The camera is 10.8 cm above the floor, greyscale, 160 × 120 pixels, so pictures are
  coarse. The same object looks very different from close up and from far away, from
  another side, or when only part of it is in the picture.

# Your task

You get two objects from the map, FIRST and SECOND, placed close together. Each comes as
one or two zoomed-in pictures with the object in a red box, with its label, its size on
the map and how far apart the two were placed.

Decide:
- `same: true`: both are the same real object, seen in different pictures (maybe from
  another side, or only a part of it, such as the end of a sofa or the side of a cabinet).
  Look at shape, texture, parts (legs, wheels, a pot, cushions) and whether size and place
  fit.
- `same: false`: two different objects. Being close on the map is not enough: different
  objects often stand close together or overlap on the map (chairs pushed under a table,
  a box beside a sofa).

Also say what each object is (`first_label`, `second_label`), from what you see in its
pictures, whatever label it came with.

Answer with one call to `decide`. Don't answer in text.
