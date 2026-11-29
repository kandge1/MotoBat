# What the line does with a module after an inspection (task 3.4 refine; line_rules.py).
# Reject/rework happens before the irreversible weld (module_spec.md §8, stations 6 and 8).

string PASS=PASS              # continue down the line
string REWORK=REWORK          # fix in line before the next irreversible step
string REJECT=REJECT          # after the weld: reject or repair offline
string HOLD=HOLD              # a feature was not seen: hold for review

std_msgs/Header header        # stamp = the DefectReport's (capture) stamp
string module_id
string stage
string action
string[] reasons
