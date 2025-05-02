/*
 * STARK: Software Tool for the Analysis of Robustness in the unKnown environment
 *
 *              Copyright (C) 2023.
 *
 * See the NOTICE file distributed with this work for additional information
 * regarding copyright ownership.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *             http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express
 * or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

package it.unicam.quasylab.jspear.examples.mcrl2;

import java.io.BufferedReader;
import java.io.IOException;
import java.io.InputStreamReader;
import java.io.OutputStream;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

import org.apache.commons.math3.random.RandomGenerator;
import org.apache.commons.math3.util.Pair;

import it.unicam.quasylab.jspear.controller.Controller;
import it.unicam.quasylab.jspear.controller.EffectStep;
import it.unicam.quasylab.jspear.ds.DataState;
import it.unicam.quasylab.jspear.ds.DataStateUpdate;

/// This is a controller that uses the MCRL2 simulator to simulate the next step of a system
public class MCRL2Controller implements Controller {
    private final MCRL2Simulator simulator;

    /// The current values of the parameters in the system.
    private String[] currentValues;

    /// The projection of the state space to the DataState.
    private final ArrayList<Integer> projection = new ArrayList<>();

    /// The list of sorts in the DataState.
    private final ArrayList<String> sorts = new ArrayList<>();

    public MCRL2Controller(String lpssimPath, String lpsPath) throws IOException {

        // Start lpssim, which is the MCRL2 simulator
        simulator = new MCRL2Simulator(lpssimPath, lpsPath);
        simulator.start();
    }

    private MCRL2Controller(MCRL2Simulator simulator, String[] currentValues) {
        this.currentValues = currentValues;
        this.simulator = simulator;
    }

    public DataState getInitialState() throws InterruptedException {
        // Create a new DataState object to represent the initial state of the numeric types.
        ArrayList<Double> values = new ArrayList<>();

        var initialParameters = simulator.getInitialParameters();

        int index = 0;
        for (Pair<String, String> parameter : simulator.getProcessParameters()) {
            if (IsNumericSort(parameter.getSecond())) {
                values.add(ParseNumericSort(parameter.getSecond(), initialParameters.get(index)));

                projection.add(index);
            }

            sorts.add(parameter.getSecond());
            index++;          
        }

        System.out.println("Projected initial state: " + values);
        System.out.println("Projection: " + projection);
        this.currentValues = initialParameters.toArray(String[]::new);

        return new DataState(values.size(), i -> values.get(i));
    }

    // Stops the simulator
    public void stop() {
        simulator.stop();
    }

    @Override
    public EffectStep<Controller> next(RandomGenerator rg, DataState state) {
        System.out.println("Current state: " + Arrays.toString(this.currentValues));

        // Get the next transitions from the simulator
        try {

            // For every value in the projection, set the corresponding value in nextValues
            int index = 0;
            for (var value : projection)
            {
                this.currentValues[value] = PrintNumericSort(sorts.get(value), state.get(index));                
                index++;
            }
            System.out.println("Updated state: " + Arrays.toString(this.currentValues));

            // Pick a transition at random
            var transitions = simulator.getNext(this.currentValues);
            int randomIndex = rg.nextInt(transitions.size());

            // Get the selected transition
            var selectedTransition = transitions.get(randomIndex);
            System.out.println("Taking transition: " + selectedTransition.getFirst());
            List<DataStateUpdate> updates = new ArrayList();
           
            int updateIndex = 0;
            var transitionUpdates = selectedTransition.getSecond().split(",");
            for (var value : projection)
            {                
                updates.add(new DataStateUpdate(updateIndex, ParseNumericSort(sorts.get(value), transitionUpdates[value])));
                updateIndex++;
            }

            System.out.println("Next state: " + Arrays.toString(this.currentValues));
            return new EffectStep<>(updates, new MCRL2Controller(simulator, transitionUpdates));       
        }
        catch (IOException | InterruptedException e) {
            System.err.println("Error getting next transitions: " + e.getMessage());
            System.exit(-1);
        } 

        // This should not be reached.
        return null;
    }

    /// Returns true iff the sort is an mCRL2 numeric sort, i.e. integers or reals.
    private static Boolean IsNumericSort(String sort) {
        return sort.equals("Bool") 
            || sort.equals("Pos") 
            || sort.equals("Nat") 
            || sort.equals("Int") 
            || sort.equals("Real");
    }

    /// Returns the numeric value of the given sort and value.
    private static Double ParseNumericSort(String sort, String value) {
        switch (sort) {
            case "Bool" -> {
                return value.equals("true") ? 1.0 : 0.0;
            }
            case "Pos" -> {
                return Double.valueOf(value);
            }
            case "Nat" -> {
                return Double.valueOf(value);
            }
            case "Int" -> {
                return Double.valueOf(value);
            }
            case "Real" -> {
                return Double.valueOf(value);
            }
            default -> throw new IllegalArgumentException("Invalid numeric sort: " + sort);
        }
    }

    private static String PrintNumericSort(String sort, double value) {
        switch (sort) {
            case "Bool" -> {
                return value == 1.0 ? "true" : "false";
            }
            case "Pos" -> {
                return String.valueOf((int) value);
            }
            case "Nat" -> {
                return String.valueOf((int) value);
            }
            case "Int" -> {
                return String.valueOf((int) value);
            }
            case "Real" -> {
                return String.valueOf(value);
            }
            default -> throw new IllegalArgumentException("Invalid numeric sort: " + sort);
        }
    }
}

/// This class is responsible for starting the MCRL2 simulator and redirecting its output
class MCRL2Simulator {

    /// A vector from process parameters and their sorts.
    private volatile ArrayList<Pair<String, String>> processParameters = new ArrayList<>();
    private volatile ArrayList<String> initialParameters = new ArrayList<>();
    private volatile ArrayList<Pair<String, String>> transitions = new ArrayList<>();
    private final OutputStream outputStream;

    private final Barrier parameterLock = new Barrier();
    private final Barrier initialLock = new Barrier();
    private final Barrier transitionLock = new Barrier();

    private final Process lpssimProcess;
    private final Thread thread;

    public MCRL2Simulator(String lpssimPath, String lpsPath) throws IOException {
        // Create ProcessBuilder for the lpssim executable
        var processBuilder = new ProcessBuilder(lpssimPath, lpsPath);
                    
        // Redirect errors to standard output
        processBuilder.redirectErrorStream(true);
        
        // Start the process
        lpssimProcess = processBuilder.start();
        outputStream = lpssimProcess.getOutputStream();

        Pattern pattern = Pattern.compile("(\\w+):\\s*([^,]+)");
        Pattern transPattern = Pattern.compile("(\\d+):\\s+(.*?)\\s+->\\s+\\[(.*?)\\]");
        
        // Handle process output in a separate thread
        thread = new Thread(() -> {
            try (BufferedReader reader = new BufferedReader(new InputStreamReader(lpssimProcess.getInputStream()))) {                
                String line;

                while ((line = reader.readLine()) != null) {
                    System.out.println("DEBUG lpssim: " + line);

                    // Check if line contains process parameters information
                    if (line.contains("process parameters:")) {
                        // Extract everything after "process parameters:"
                        String paramsStr = line.split("process parameters:")[1].trim();
                        
                        // Split by comma to get individual parameters
                        String[] paramParts = paramsStr.split(",");
                        
                        for (String paramPart : paramParts) {
                            // Use regex to extract name and sort
                            Matcher matcher = pattern.matcher(paramPart.trim());
                            
                            if (matcher.find()) {
                                String name = matcher.group(1);
                                String sort = matcher.group(2).trim();
                                System.out.println("Found parameter " + processParameters.size() + ": " + name + " of sort " + sort);
                                processParameters.add(new Pair<>(name, sort));
                            }
                        }

                        // Notify that process parameters have been set
                        parameterLock.set();
                    }

                    // Check if line contains the initial values.
                    if (initialParameters.isEmpty() && line.contains("initial state: ")) {
                        // Extract everything after "initial state: " and remove the square brackets.
                        String paramsStr = line.split("initial state: ")[1].trim();
                        paramsStr = paramsStr.substring(1, paramsStr.length() - 1);
                        
                        // Split by comma to get individual parameters
                        String[] paramParts = paramsStr.split(",");
                        
                        for (String paramPart : paramParts) {
                            System.out.println("Found initial value " + initialParameters.size() + ": " + paramPart);

                            initialParameters.add(paramPart.trim());
                        }

                        // Notify that initial parameters have been set
                        initialLock.set();
                    }

                    // Check if line contains a transition
                    Matcher transMatcher = transPattern.matcher(line);
                        
                    if (transMatcher.find()) {
                        String transitionNumber = transMatcher.group(1);
                        String actionName = transMatcher.group(2);
                        String resultState = transMatcher.group(3);
                        
                        System.out.println("Transition " + transitionNumber + " with label " + actionName);
                        transitions.add(new Pair<>(actionName, resultState));
                    }

                    if (line.contains("?")) {
                        // Simulator is waiting for input
                        transitionLock.set();
                    }
                }
            } catch (IOException e) {
                System.err.println("Error reading process output: " + e.getMessage());
                Thread.currentThread().interrupt();                
            }
        });
    }

    /// Actually starts the simulation process.
    public void start() {
        thread.start();
    }

    public void stop() {
        lpssimProcess.destroy();
        thread.interrupt();
    }

    /// Returns a list of transitions possitble from the current state.
    synchronized public ArrayList<Pair<String, String>> getNext(String[] currentValues) throws InterruptedException, IOException {
        transitionLock.reset();
        String updateEnvironment = "env [" + String.join(",", currentValues) + "]\n";
        System.out.println("DEBUG lpssim: " + updateEnvironment);
        outputStream.write(updateEnvironment.getBytes());
        outputStream.flush();
        transitionLock.waitFor();        

        return transitions;
    }

    public ArrayList<Pair<String, String>> getProcessParameters() throws InterruptedException {
        parameterLock.waitFor();
        return processParameters;
    }

    public ArrayList<String> getInitialParameters() throws InterruptedException {
        initialLock.waitFor();
        return initialParameters;
    }
}

class Barrier {
    private final Object lock = new Object();
    private Boolean set = false;

    public void set() {
        synchronized (lock) {
            set = true;
            lock.notifyAll();
        }
    }

    public void reset() {
        synchronized (lock) {
            set = false;
        }
    }

    public void waitFor() throws InterruptedException {
        synchronized (lock) {
            while (!set) {
                lock.wait();
            }
        }
    }

}