'''Reads the logs written and plots the x, y, and z positions'''
import matplotlib.pyplot as plt

LOG = open('log.txt', 'r')
time = []
x = []
y = []
z = []
for line in LOG:
    line = line.rstrip('\n')
    data = line.split(',')
    data = [float(x) for x in data]
    time.append(data[0])
    x.append(data[1])
    y.append(data[2])
    z.append(data[3])
LOG.close()

plt.figure()
plt.plot(time, x)
plt.xlabel('Time')
plt.ylabel('Position')
plt.title('x')

plt.figure()
plt.plot(time, y)
plt.xlabel('Time')
plt.ylabel('Position')
plt.title('y')

plt.figure()
plt.plot(time, z)
plt.xlabel('Time')
plt.ylabel('Position')
plt.title('z')

plt.show()
