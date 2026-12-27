test -s draft_s1500_101.txt || (env FLEX=draft STEADY=1500 SEED=101 node ../../../node_modules/.cache/research-shoves.mjs base 1 > draft_s1500_101.part && mv draft_s1500_101.part draft_s1500_101.txt)
test -s draft_s1500_102.txt || (env FLEX=draft STEADY=1500 SEED=102 node ../../../node_modules/.cache/research-shoves.mjs base 1 > draft_s1500_102.part && mv draft_s1500_102.part draft_s1500_102.txt)
test -s draft_s1500_103.txt || (env FLEX=draft STEADY=1500 SEED=103 node ../../../node_modules/.cache/research-shoves.mjs base 1 > draft_s1500_103.part && mv draft_s1500_103.part draft_s1500_103.txt)
test -s draft_s1500_104.txt || (env FLEX=draft STEADY=1500 SEED=104 node ../../../node_modules/.cache/research-shoves.mjs base 1 > draft_s1500_104.part && mv draft_s1500_104.part draft_s1500_104.txt)
