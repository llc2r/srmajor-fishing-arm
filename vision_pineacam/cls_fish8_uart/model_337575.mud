
[basic]
type = axmodel
model_npu = model_337575_npu.axmodel
model_vnpu = model_337575_vnpu.axmodel

[extra]
model_type = classifier
input_type = rgb

input_cache = true
output_cache = true
input_cache_flush = false
output_cache_inval = true

labels = 小红鱼一号, 小红鱼二号, 彩虹三号, 彩虹四号, 小黑鱼2号, 彩虹一号, 彩虹二号, 小黑鱼一号

mean = 123.5, 123.5, 123.5
scale = 0.017124753831663668, 0.017124753831663668, 0.017124753831663668

