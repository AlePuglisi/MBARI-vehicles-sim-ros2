# Classes of a semantic segmentation camera.
# The order of the arrays is the order of the channels of the confidence image.
std_msgs/Header header
uint16[] ids                 # class ids, as written in the class masks (0 = background/unlabelled)
string[] names               # class names ("" if not defined in <semantic_classes>)
std_msgs/ColorRGBA[] colors  # colors of the classes in the color masks
float32[] confusion          # n x n, row-major: probability that a whole object of class ids[i] is predicted as ids[j]
                             # (from <confusion_table>; identity if no confusion is defined or it is disabled in the camera)
